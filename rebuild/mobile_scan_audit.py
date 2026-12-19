"""Post-registration diagnostic on frozen, disjoint fixed measurements. No scene."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
from scipy.spatial import cKDTree
from .mobile_scan import fixed_index,digest,deproject
from .mobile_scan_refine import Overlap


def key(p):
    return np.ascontiguousarray(p,dtype='<f4').view('V12').ravel()


def withheld(path):
    index,n,offset=fixed_index(path)
    if n<=2_000_000:
        raise ValueError('No independent fixed reservoir on a small run')
    # Systematic sample across all station payloads. No dependence on pose or score.
    stride=max(1,(n+999999)//1000000)
    with path.open('rb') as stream:
        stream.seek(offset)
        rows=[]
        for i in range(0,n,250000):
            count=min(250000,n-i)
            p=np.fromfile(stream,'<f4',3*count).reshape(count,3)[(-i)%stride::stride]
            rows.append(p[p[:,2]<2.4])
    sampled=np.concatenate(rows)
    excluded=np.isin(key(sampled),key(index))
    other=sampled[~excluded]
    if not len(other):
        raise ValueError('No independently withheld fixed observations')
    return other.astype(float),dict(registration_count=len(index),stride=stride,
                                    excluded_exact_matches=int(excluded.sum()),independent_count=len(other))


def audit(source,replay):
    t=time.perf_counter()
    a,b=[json.loads((root/'fusion.json').read_text(encoding='utf8')) for root in (source,replay)]
    for name in ('scan.ply','mobile_evidence.npz'):
        if not a['sha256'][name]==b['sha256'][name]==digest(source/name)==digest(replay/name):
            raise ValueError('Evidence mismatch')
    xyz,index=withheld(source/'scan.ply')
    tree=cKDTree(xyz)
    residuals=[]
    with np.load(source/'mobile_evidence.npz',allow_pickle=False) as archive:
        pixels=archive['raw_pixel']
        depth=archive['raw_depth_mm']
        for old,new in zip(a['frames'],b['frames'],strict=True):
            if any(old[k]!=new[k] for k in ('t','raw_count','raw_start','odometry')):
                raise ValueError('Changed exposure or odometry')
            if old['raw_count']<40:
                continue
            i=old['raw_start']
            sl=slice(i,i+old['raw_count'])
            obs=deproject(pixels[sl],depth[sl])
            op=Overlap(xyz,tree,np.asarray(old['odometry']),obs,search_limit=8192)
            if len(op.fixed)<15:
                continue
            op.test[:]=True  # Entire complementary set is held out.
            residuals.append(np.column_stack([op.audit(np.asarray(f['estimate'])) for f in (old,new)]))
    d=np.vstack(residuals)
    return dict(source=source.name,replay=replay.name,source_sha256=digest(source/'fusion.json'),
                replay_sha256=digest(replay/'fusion.json'),index=index,frames=len(residuals),
                method='Frozen associations in odometry. Mean clipped point-to-plane diagnostic. '
                       'Misses and errors above 90 mm assigned 90 mm. Unused in fit or gate.',
                observations=len(d),before_mm=float(1000*d[:,0].mean()),
                after_mm=float(1000*d[:,1].mean()),wall_s=round(time.perf_counter()-t,3))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('replay',type=Path)
    args=p.parse_args()
    result=audit(args.source,args.replay)
    with (args.replay/'unused-fixed-audit.json').open('x',encoding='utf8') as out:
        json.dump(result,out,indent=2,allow_nan=False)
    print(json.dumps(result,indent=2))
