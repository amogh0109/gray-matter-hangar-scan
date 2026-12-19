"""Independent post-run evaluation. No simulator, planner or historical maps."""
import argparse
import datetime
import hashlib
import json
import math
from pathlib import Path
import sys
import time

import igl
import numpy as np
from scipy.spatial import cKDTree

if __package__:
    sys.path.insert(0,str(Path(__file__).resolve().parent))
import evaluate
from stream_storage import merged_output,xyz_block

RADII = (3,100)
SAMPLES = 1_000_000
SEED = 42
BLOCK = 250_000


def sha(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def check(condition,message):
    if not condition:
        raise ValueError(message)


def header(stream,path):
    """Consume the canonical binary XYZ PLY header, or raw .bin byte triples."""
    if path.suffix.lower() in ('.bin','.xyz32'):
        n,tail=divmod(path.stat().st_size,12)
        check(not tail,'Truncated raw XYZ')
        return n
    lines=[]
    for _ in range(128):
        line=stream.readline(4096)
        check(line.endswith(b'\n'),'Truncated PLY header')
        line=line.decode('ascii').strip()
        if line=='end_header':
            break
        if not line.startswith(('comment ','obj_info ')):
            lines.append(line.split())
    else:
        raise ValueError('Oversized PLY header')
    check(len(lines)==6 and lines[0]==['ply'] and
          lines[1]==['format','binary_little_endian','1.0'] and
          lines[2][:2]==['element','vertex'] and
          all(row in (['property','float',key],['property','float32',key])
              for row,key in zip(lines[3:],'xyz')),'Expected little-endian float32 XYZ only')
    n=int(lines[2][2])
    check(n>=0 and stream.tell()+12*n==path.stat().st_size,'PLY length mismatch')
    return n


def blocks(path,size=BLOCK):
    with path.open('rb') as stream:
        n=header(stream,path)
        while n:
            count=min(n,size)
            data=xyz_block(stream,count)
            check(len(data)==count and np.isfinite(data).all(),'Invalid XYZ block')
            yield data
            n-=count


def reference(vertices,faces):
    """Identical area draw sequence and arithmetic to evaluate.coverage."""
    area=np.cumsum(igl.doublearea(vertices,faces)*.5)
    check(len(area) and 0<area[-1]<np.inf,'Invalid reference area')
    rng=np.random.default_rng(SEED)
    surface=np.empty((SAMPLES,3))
    for start in range(0,SAMPLES,evaluate.BATCH):
        out=surface[start:start+evaluate.BATCH]
        choice,u,v=rng.random((len(out),3)).T
        idx=np.searchsorted(area,choice*area[-1],side='right')
        a,b,c=vertices[faces[idx]].transpose(1,0,2)
        flip=u+v>1
        u[flip],v[flip]=1-u[flip],1-v[flip]
        out[:]=a+u[:,None]*(b-a)+v[:,None]*(c-a)
    return float(area[-1]),surface


def point_stats(total,count,sum_sq):
    return dict(total=total,accepted=count,dropped=total-count,cutoff_mm=100.,
                rms_point_to_mesh_mm=1000*math.sqrt(sum_sq/count) if count else None)


class Score:
    def __init__(self,mesh,workers=2):
        self.v,self.f=igl.read_triangle_mesh(str(mesh))
        self.area,self.surface=reference(self.v,self.f)
        self.mesh=igl.AABB()
        self.mesh.init(self.v,self.f)
        self.best=np.full(SAMPLES,np.inf)
        self.order=np.argsort(self.surface,axis=0)
        self.sorted=np.take_along_axis(self.surface,self.order,axis=0)
        self.workers=workers
        self.total=self.accepted=0
        self.sum_sq=0.

    def update(self,block):
        if not len(block):
            return
        xyz=block.astype(np.float64,copy=False)
        d2=self.mesh.squared_distance(self.v,self.f,xyz)[0]
        check(np.isfinite(d2).all() and np.all(d2>=0),'Invalid surface distance')
        keep=d2<=evaluate.LIMIT_M**2
        self.total+=len(xyz)
        self.accepted+=int(keep.sum())
        self.sum_sq+=float(d2[keep].sum())
        if not keep.any():
            return
        p=xyz if keep.all() else xyz[keep]
        # Conservative axis-aligned bounds. A spatially local acquisition block
        # usually needs a small subset of the million fixed surface samples.
        lo=np.array([v.min() for v in p.T])-.100001
        hi=np.array([v.max() for v in p.T])+.100001
        intervals=[]
        for j in range(3):
            left,right=np.searchsorted(self.sorted[:,j],[lo[j],hi[j]])
            intervals.append((right-left,j,left,right))
        _,axis,left,right=min(intervals)
        idx=self.order[left:right,axis]
        idx=idx[self.best[idx]>.003]
        for j in range(3):
            if j!=axis:
                q=self.surface[idx,j]
                idx=idx[(q>=lo[j])&(q<=hi[j])]
        if not len(idx):
            return
        # Native returns are already angle-ordered. Sliding-midpoint splits
        # avoid a full median partition while preserving exact query distances.
        tree=cKDTree(p,compact_nodes=False,balanced_tree=False,leafsize=32)
        for i in range(0,len(idx),100000):
            target=idx[i:i+100000]
            d=tree.query(self.surface[target],workers=self.workers,
                         distance_upper_bound=math.nextafter(.100,math.inf))[0]
            self.best[target]=np.minimum(self.best[target],d)

    def summary(self):
        counts={}
        for r in RADII:
            hits=int((self.best<=r/1000).sum())
            counts[f'{r}mm']=dict(hits=hits,percent=100*hits/SAMPLES,
                                   wilson_95_percent=evaluate.wilson_percent(hits,SAMPLES))
        return dict(samples=SAMPLES,seed=SEED,mesh_area_m2=self.area,coverage=counts,
                    points=point_stats(self.total,self.accepted,self.sum_sq))


def read_json(path):
    return json.loads(path.read_text(encoding='utf8'))


def inputs(root):
    manifest=root/'cloud_manifest.json'
    if manifest.exists():
        data=read_json(manifest)
        check(data.get('fixed'),'Empty manifest')
        for entry in data['fixed']+data.get('mobile',[]):
            check(all(k in entry for k in ('file','points','sha256')),'Incomplete chunk manifest')
        return data
    fusion=read_json(root/'fusion.json') if (root/'fusion.json').exists() else {}
    def item(file,role):
        return dict(file=file,points=fusion.get(role+'_points'),sha256=fusion.get('sha256',{}).get(file))
    return dict(fixed=[item('scan.ply','fixed')],
                mobile=[item('mobile.ply','mobile')] if (root/'mobile.ply').exists() else [])


def score_run(root,mesh,size=BLOCK,workers=2,verify=True,cache_fixed=False):
    root,mesh=Path(root).resolve(),Path(mesh).resolve()
    check(0<size<=2_000_000,'Use a positive block size up to 2M')
    started=time.perf_counter()
    data=inputs(root)
    result=dict(run=root.name,mesh_sha256=sha(mesh),block_size=size,sources=[],
                protocol='World metres, identity, seed 42, 1M full area. Exclude >100 mm. '
                         'Inclusive 3 and 100 mm nearest accepted point.')
    score=Score(mesh,workers)
    payload=hashlib.sha256()
    seen=set()
    for role in ('fixed','mobile'):
        if not data.get(role):
            continue
        start_n,start_k,start_ss=score.total,score.accepted,score.sum_sq
        for entry in data[role]:
            path=(root/entry['file']).resolve()
            check(path.is_relative_to(root) and path not in seen,'Unsafe or duplicate chunk path')
            seen.add(path)
            file_hash=sha(path)
            if entry.get('sha256') is not None:
                check(file_hash==entry['sha256'],'SHA-256 mismatch '+str(path))
            n=0
            for xyz in blocks(path,size):
                n+=len(xyz)
                payload.update(xyz)
                score.update(xyz)
            if entry.get('points') is not None:
                check(n==entry['points'],'Chunk count mismatch')
            result['sources'].append(dict(role=role,file=entry['file'],points=n,sha256=file_hash))
        result['fixed' if role=='fixed' else 'merged']=score.summary()
        if role=='fixed' and cache_fixed:
            check(verify and not data.get('mobile'),'Use --cache-fixed on verified fixed stages only')
        if role=='mobile':
            result['mobile_point_errors']=point_stats(score.total-start_n,score.accepted-start_k,
                                                       score.sum_sq-start_ss)
    result['xyz_sha256']=payload.hexdigest()
    if 'merged' in result:
        result['gain']={}
        for r in ('3mm','100mm'):
            delta=result['merged']['coverage'][r]['hits']-result['fixed']['coverage'][r]['hits']
            result['gain'][r]=dict(additional_hits=delta,percentage_points=delta/10000)
    merged=merged_output(root) if 'merged' in result else root/'merged.ply'
    if merged.exists():
        combined=hashlib.sha256()
        for xyz in blocks(merged,size):
            combined.update(xyz)
        check(combined.digest()==payload.digest(),'Merged PLY differs from component order')
        result['merged_sha256']=sha(merged)
    if verify:
        from stream_provenance import audit
        result['provenance']=audit(root,result)
    if cache_fixed:
        from stream_union import freeze
        cache=freeze(score,root,result['mesh_sha256'],result['xyz_sha256'],
                     result['sources'],'fixed',result['provenance'])
        result['cache_file']=cache.name
    result['processing_wall_s']=round(time.perf_counter()-started,3)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('mesh',type=Path)
    parser.add_argument('--block',type=int,default=BLOCK)
    parser.add_argument('--workers',type=int,default=2)
    parser.add_argument('--cloud-only',action='store_true',help='Diagnostic only, skip reconstruction')
    parser.add_argument('--cache-fixed',action='store_true',help='Save audited fixed hit bits in offline staging')
    args=parser.parse_args()
    r=score_run(args.root,args.mesh,args.block,args.workers,not args.cloud_only,args.cache_fixed)
    r['time']=datetime.datetime.now().astimezone().isoformat()
    name=datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f-')+'dual-'+args.root.name+'.json'
    snapshot=Path(__file__).resolve().parent/'history'/name
    with snapshot.open('x',encoding='utf8') as stream:
        json.dump(r,stream,indent=2,allow_nan=False)
    check(read_json(snapshot)==r,'Snapshot mismatch')
    print(snapshot)
    print(json.dumps({k:v for k,v in r.items() if k not in ('sources',)},indent=2))


if __name__=='__main__':
    main()
