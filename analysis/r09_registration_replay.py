"""Replay sealed R08 measurement receipts with R09 odometry and registration."""
import argparse
from collections import Counter
import json
from pathlib import Path
import time
import numpy as np
from scipy.spatial import cKDTree
from rebuild.r08_registration import Reference,stable_pixels,inside,apply
from rebuild.r08_pixels import measured
from rebuild.r08_optical import local
from rebuild import r09_registration as r09
from rebuild import r08_compact as compact


def measured_index(folder,group=None):
    """Same global measured stride, optionally restrict to one replicate pass."""
    report=compact.load(folder)
    stride=(report['points']+11999999)//12000000
    parts=[]
    for root,s in compact._spans(folder,report):
        if group is not None and root.name!=f'pass{group}':
            continue
        mm=np.memmap(compact.retained_path(root,s),dtype=compact.EVIDENCE,mode='r')
        part=mm[(-s['offset'])%stride::stride].copy()
        del mm
        parts.append(compact._projection(root,s)(part))
    index=np.concatenate(parts)
    return index[np.argsort(index[:,0])]


def verify_other_pass(source,T,reference):
    cells=np.floor(source/.05).astype(np.int64)
    held=source[(cells@np.array([19,31,7]))%5==0]
    points=apply(held,T)
    if len(points)<100:
        return dict(status='insufficient reserved pixels')
    dest=reference.patch(points,.08)
    previous=r09.measured_patch(dest,np.eye(4))
    if previous is None:
        return dict(status='insufficient second-pass geometry')
    return r09.sequence_check(source,T,previous)


def run(out,index,report,sequence=False,split=False):
    records=[json.loads(p.read_bytes()) for p in sorted((out/'mr130').glob('*.json'))]
    motion=json.loads((out/'motion.json').read_bytes())
    # The trace contains simulator state. Only the estimated pose list is used.
    estimates=motion['estimates']
    run=json.loads((out/'run.json').read_bytes())
    eyes=np.asarray([p['xyz'] for p in run['stations']],float)
    margin=run['acquisition']['fixture_margin_m']
    reference=Reference.__new__(Reference)
    reference.index=measured_index(out,0) if split else np.load(index,allow_pickle=False,mmap_mode='r')
    validation=None
    if split:
        validation=Reference.__new__(Reference)
        validation.index=measured_index(out,1)
    prior=r09.TrajectoryRegistrar(estimates[0]['pose']) if sequence else r09.OdometryPrior(estimates[0]['pose'])
    i=0
    previous=None
    accepted=Counter()
    start=time.monotonic()
    with report.open('x',encoding='utf8') as log:
        for j,rec in enumerate(records):
            while i+1<len(estimates) and estimates[i+1]['t']<=rec['t']+1e-6:
                a,b=np.asarray(estimates[i]['pose']),np.asarray(estimates[i+1]['pose'])
                delta=r09.rotation2(a[2]).T@(b[:2]-a[:2])
                da=np.arctan2(np.sin(b[2]-a[2]),np.cos(b[2]-a[2]))
                prior.update([*delta,da])
                i+=1
            if abs(estimates[i]['t']-rec['t'])>1e-5:
                raise ValueError('No contemporaneous measured joint/base estimate')
            T=np.asarray(rec['prior'],float)
            base=np.asarray(estimates[i]['pose'])
            z,pixels=measured(out,j,rec)
            candidates=stable_pixels(z)
            p=candidates[::max(1,len(candidates)//45000)]
            source=local(p,z.ravel()[p])
            source=source[inside(apply(source,T),eyes,margin)]
            if sequence:
                corrected,gate=prior.register(source,reference,T,base)
                C=np.asarray(gate['prior_covariance'])
            else:
                C=prior.camera_covariance(base,T)
                corrected,gate=r09.align(source,reference,T,C)
            n=0
            if gate['accepted']:
                for k in range(0,len(candidates),150000):
                    ids=candidates[k:k+150000]
                    n+=int(inside(apply(local(ids,z.ravel()[ids]),corrected),eyes,margin).sum())
            accepted[gate['reason']]+=1
            data=dict(frame=j,t=rec['t'],previous_accepted=rec['accepted'],previous_points=rec['points'],
                      stable_pixels=len(candidates),new_points=n,new_pose=corrected.tolist(),**gate)
            if validation is not None and gate['accepted']:
                data['independent_fixed_pass']=verify_other_pass(source,corrected,validation)
            log.write(json.dumps(data,allow_nan=False)+'\n')
            log.flush()
            print(j,n,gate['reason'],np.round(np.sqrt(np.diag(C))*1000,1),
                  round(gate.get('innovation_squared',-1),2),round(gate.get('held_after_mm',-1),2),
                  round(time.monotonic()-start,1),flush=True)
    print(dict(accepted))


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('out',type=Path)
    p.add_argument('index',type=Path)
    p.add_argument('report',type=Path)
    p.add_argument('--sequence',action='store_true')
    p.add_argument('--split-validation',action='store_true')
    p.add_argument('--build-index',action='store_true')
    a=p.parse_args()
    if a.build_index:
        with a.index.open('xb') as f:
            np.save(f,measured_index(a.out),allow_pickle=False)
    run(a.out,a.index,a.report,a.sequence,a.split_validation)
