"""Offline paired comparison of recorded whole-frame contributions after registration."""
import argparse
import datetime
import json
from pathlib import Path
import numpy as np

if __package__:
    from .stream_union import HERE,REF,load_cache,se
else:
    from stream_union import HERE,REF,load_cache,se
from stream_provenance import mobile


def trial(root,cache,mesh=REF):
    root=root.resolve()
    meta,bits=load_cache(cache)
    fusion=se.read_json(root/'fusion.json')
    check=se.check
    check(meta['role']=='fixed' and meta['mesh_sha256']==se.sha(mesh),'Wrong reference')
    check(len(meta['sources'])==1 and
          meta['sources'][0]['sha256']==fusion['sha256']['scan.ply']==se.sha(root/'scan.ply'),
          'Fixed hash mismatch')
    check(fusion['sha256']['mobile.ply']==se.sha(root/'mobile.ply'),'Mobile hash mismatch')
    count,images=mobile(root,[dict(file='mobile.ply')],fusion)
    check(images==len(fusion['frames']) and count==fusion['mobile_points'],'Native frames required')
    frames=fusion['frames']
    poses=np.array([f['odometry'] for f in frames])
    offset=np.linalg.norm(poses[:,0:2]-poses[0,0:2],axis=1)
    angle=np.abs((poses[:,2]-poses[0,2]+np.pi)%(2*np.pi)-np.pi)
    i=np.arange(len(frames))
    same=np.flatnonzero((i>0)&(offset<.02)&(angle<.02))
    moved=np.flatnonzero((i>0)&(offset>.5))
    check(len(same)>0 and len(moved)>0,'Missing same-pose or relocated measurement')
    a,b=int(same[0]),int(moved[0])
    ids=[0,a,b]
    out=dict(run=root.name,sha256=fusion['sha256'],fixed_cache=cache.name,
             definition='First exposure, first repeat within 20 mm and 0.02 rad of it, first '
                        'relocation over 0.5 m. All registered poses held fixed after joint fit. '
                        'Different physical runtimes. Whole-object scores only.',
             selected=[dict(index=j,time=frames[j]['t'],added=frames[j]['added'],
                            distance_m=float(offset[j]),angle_rad=float(angle[j])) for j in ids],
             mesh_sha256=se.sha(mesh),samples=se.SAMPLES,seed=se.SEED,results={})
    score=se.Score(mesh)
    stored={}
    file=root/'mobile.ply'
    with file.open('rb') as stream:
        se.header(stream,file)
        start=stream.tell()
        for j in ids:
            f=frames[j]
            stream.seek(start+12*f['start'])
            points=np.fromfile(stream,dtype='<f4',count=3*f['added']).reshape(-1,3)
            score.best.fill(np.inf)
            score.total=score.accepted=0
            score.sum_sq=0.
            score.update(points)
            stored[j]=(score.best.copy(),score.total,score.accepted,score.sum_sq)
    for label,choice in [('fixed',[]),('one',[0]),('repeat',[0,a]),('relocate',[0,b])]:
        score.total,score.accepted,score.sum_sq=meta['total'],meta['accepted'],meta['sum_sq']
        score.best.fill(np.inf)
        for v,mask in reversed(list(zip(se.RADII,bits))):
            score.best[np.unpackbits(mask).astype(bool)]=v/1000.
        for j in choice:
            d,n,k,ss=stored[j]
            score.best=np.minimum(score.best,d)
            score.total+=n
            score.accepted+=k
            score.sum_sq+=ss
        out['results'][label]=score.summary()
    return out


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('cache',type=Path)
    parser.add_argument('--mesh',type=Path,default=REF)
    args=parser.parse_args()
    results=trial(args.root,args.cache,args.mesh)
    now=datetime.datetime.now().astimezone()
    results['time']=now.isoformat()
    snapshot=HERE/'history'/(now.strftime('%Y%m%d-%H%M%S-%f')+'-whole-views.json')
    with snapshot.open('x',encoding='utf8') as f:
        json.dump(results,f,indent=2,allow_nan=False)
    se.check(se.read_json(snapshot)==results,'Snapshot mismatch')
    print(snapshot)
    print(results['selected'])
    for name,record in results['results'].items():
        print(name,record['points'],record['coverage'])
