"""Offline whole-pass bitset union. No sampling positions exported to controllers."""
from pathlib import Path
import argparse
import datetime
import hashlib
import json
import os
import time

import numpy as np
if __package__:
    from . import stream_eval as se
else:
    import stream_eval as se
from stream_provenance import audit

HERE=Path(__file__).resolve().parent
LEGACY_CACHE=HERE/'.staging'/'dual'
EXTERNAL=Path('F:/GrayMatter-runs/offline-audit/dual')
CACHE=Path(os.environ.get('GRAYMATTER_OFFLINE_CACHE',str(
    EXTERNAL if EXTERNAL.parent.parent.is_dir() else LEGACY_CACHE)))
REF=HERE.parent/'public/models/b787_10.stl'


def resolve_cache(name):
    """Read prior sealed records in place. Write new caches only under CACHE."""
    for directory in (CACHE,LEGACY_CACHE):
        file=(directory/name).resolve()
        se.check(file.parent==directory.resolve(),'Unexpected cache location')
        if file.is_file():
            return file
    raise FileNotFoundError(name)


def freeze(score,root,mesh_sha,source,filelist,role,audited):
    """Cache two full-object bitsets and the sufficient RMS statistics."""
    bits=np.stack([np.packbits(score.best<=r/1000) for r in se.RADII])
    meta=dict(run=root.name,role=role,mesh_sha256=mesh_sha,samples=se.SAMPLES,seed=se.SEED,
              radii_mm=list(se.RADII),limit_m=.1,cloud_sha256=source,sources=filelist,
              audit=audited,accepted=score.accepted,total=score.total,sum_sq=score.sum_sq,
              bit_sha256=hashlib.sha256(bits).hexdigest())
    CACHE.mkdir(exist_ok=True,parents=True)
    name=hashlib.sha256(json.dumps(meta,sort_keys=True).encode()).hexdigest()
    dest=CACHE/(name+'.npz')
    if not dest.exists():
        with dest.open('xb') as f:
            np.savez(f,bits=bits,meta=json.dumps(meta,sort_keys=True))
    saved,raw=load_cache(dest)
    se.check(saved==meta and np.array_equal(bits,raw),'Cache record mismatch')
    return dest


def build(root,mesh=REF):
    root=root.resolve()
    records=se.inputs(root)
    mesh_hash=se.sha(mesh)
    s=se.Score(mesh,workers=2)
    paths=[]
    files=[]
    combined=hashlib.sha256()
    states={}
    seen=set()
    for role in ('fixed','mobile'):
        if not records.get(role):
            continue
        seen.clear()
        points=hashlib.sha256()
        for entry in records[role]:
            file=(root/entry['file']).resolve()
            se.check(file.is_relative_to(root) and file not in seen,'Invalid chunk')
            seen.add(file)
            digest=se.sha(file)
            se.check(entry.get('sha256') in (None,digest),'Cloud hash mismatch')
            n=0
            for p in se.blocks(file):
                points.update(p)
                combined.update(p)
                s.update(p)
                n+=len(p)
            se.check(entry.get('points') in (None,n),'Cloud count mismatch')
            files.append(dict(file=entry['file'],role=role,points=n,sha256=digest))
        # No individual mobile coverage figures. Store only sufficient union evidence.
        states[role]=(points.hexdigest(),s.total,s.accepted,s.sum_sq,s.best.copy())
        s.best.fill(np.inf)
        s.total=s.accepted=0
        s.sum_sq=0.
    provenance=dict(sources=files)
    merged=root/'merged.ply'
    if merged.exists():
        xyz=hashlib.sha256()
        for p in se.blocks(merged):
            xyz.update(p)
        se.check(xyz.digest()==combined.digest(),'Merged payload mismatch')
        provenance['merged_sha256']=se.sha(merged)
    audited=audit(root,provenance)
    for role,(digest,s.total,s.accepted,s.sum_sq,s.best) in states.items():
        dest=freeze(s,root,mesh_hash,digest,[f for f in files if f['role']==role],role,audited)
        paths.append(dest)
        print(dest,flush=True)
    return paths


def load_cache(file):
    with np.load(file,allow_pickle=False) as data:
        meta=json.loads(str(data['meta']))
        bits=data['bits']
    se.check(file.stem==hashlib.sha256(json.dumps(meta,sort_keys=True).encode()).hexdigest(),
             'Cache key mismatch')
    se.check(hashlib.sha256(bits).hexdigest()==meta['bit_sha256'],'Cache checksum mismatch')
    se.check(meta['samples']==se.SAMPLES and meta['seed']==se.SEED and
             meta['radii_mm']==list(se.RADII) and meta['limit_m']==.1 and
             bits.shape==(2,se.SAMPLES//8),'Incompatible score protocol')
    return meta,bits


def combine(files):
    masks=np.zeros((2,se.SAMPLES//8),np.uint8)
    mesh=None
    total=accepted=0
    sum_sq=0.
    sources=[]
    hashes=set()
    for file in files:
        m,b=load_cache(file)
        mesh=mesh or m['mesh_sha256']
        se.check(mesh==m['mesh_sha256'],'Cannot combine different reference meshes')
        se.check(m['cloud_sha256'] not in hashes,'Duplicate input payload')
        hashes.add(m['cloud_sha256'])
        masks|=b
        total+=m['total']
        accepted+=m['accepted']
        sum_sq+=m['sum_sq']
        sources.append(dict(run=m['run'],role=m['role'],cloud_sha256=m['cloud_sha256'],cache=file.name,
                            files=m['sources']))
    se.check(any(item['role']=='fixed' for item in sources),'A fixed baseline is required')
    coverage={}
    for radius,mask in zip(se.RADII,masks):
        hits=int(np.unpackbits(mask).sum())
        coverage[f'{radius}mm']=dict(hits=hits,percent=100*hits/se.SAMPLES,
                                     wilson_95_percent=se.evaluate.wilson_percent(hits,se.SAMPLES))
    return dict(sources=sources,seed=se.SEED,samples=se.SAMPLES,mesh_sha256=mesh,
                points=se.point_stats(total,accepted,sum_sq),coverage=coverage)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build',type=Path,action='append',default=[])
    parser.add_argument('--include',type=Path,action='append',default=[])
    parser.add_argument('--mesh',type=Path,default=REF)
    args=parser.parse_args()
    start=time.perf_counter()
    files=list(args.include)
    for run in args.build:
        files.extend(build(run,args.mesh))
    result=combine(files)
    now=datetime.datetime.now().astimezone()
    result.update(time=now.isoformat(),processing_wall_s=round(time.perf_counter()-start,3),
                  protocol='Whole-pass union of audited measurements. Does not certify a combined physical mission.')
    output=HERE/'history'/(now.strftime('%Y%m%d-%H%M%S-%f')+'-whole-union.json')
    with output.open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    se.check(se.read_json(output)==result,'Union snapshot mismatch')
    print(output)
    print(json.dumps(result,indent=2))


if __name__=='__main__':
    main()
