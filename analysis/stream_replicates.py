"""Strictly offline sensitivity study on a finished binary XYZ file.

Counts fresh surface samples only. No merge inputs except the final submitted
PLY and its fixed-prefix length. No cache, historical hit masks or score input.
"""
from datetime import datetime
import argparse
import hashlib
import json
import math
from pathlib import Path
import time

import igl
import numpy as np
from scipy.spatial import cKDTree

SEEDS=(42,20261217,8675309)
N=1_000_000
BLOCK=100_000


def require(ok,msg):
    if not ok:
        raise ValueError(msg)


def digest(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def samples(vertices,faces,seed,count=N):
    # Independent triangle area calculation. Use the historical fold for 42
    # and independent sqrt-barycentric draws for the other two seeds.
    a,b,c=vertices[faces].transpose(1,0,2)
    area=np.linalg.norm(np.cross(b-a,c-a),axis=1)/2
    if seed==42:
        # Match original libigl accumulation to reproduce the exact control.
        np.testing.assert_allclose(area,igl.doublearea(vertices,faces)/2,rtol=1e-8,atol=1e-10)
        area=igl.doublearea(vertices,faces)/2
    cumulative=area.cumsum()
    rng=np.random.default_rng(seed)
    out=np.empty((count,3),dtype='<f8')
    for start in range(0,count,100000):
        x=out[start:start+100000]
        r,u,v=rng.random((len(x),3)).T
        if seed==42:
            mask=u+v>1
            u[mask],v[mask]=1-u[mask],1-v[mask]
        else:
            t=np.sqrt(u)
            u,v=t*(1-v),t*v
        k=np.searchsorted(cumulative,r*cumulative[-1],side='right')
        x[:]=a[k]+u[:,None]*(b[k]-a[k])+v[:,None]*(c[k]-a[k])
    return out,float(cumulative[-1])


class Hits:
    def __init__(self,surface):
        self.surface=surface
        self.flags=np.zeros(len(surface),np.uint8)
        self.refresh()

    def refresh(self):
        ids=np.flatnonzero(self.flags!=2)
        self.order=[ids[np.argsort(col[ids])] for col in self.surface.T]
        self.sorted=[self.surface[ix,j] for j,ix in enumerate(self.order)]

    def add(self,points):
        # A point at <=100 mm from a sampled surface location necessarily
        # has triangle distance <=100 mm. Thus points rejected by the judge
        # cutoff cannot produce a hit at either radius. RMS is not recomputed.
        if not len(points):
            return
        lo=np.array([x.min() for x in points.T],float)-.100002
        hi=np.array([x.max() for x in points.T],float)+.100002
        options=[]
        for j,axis in enumerate(self.sorted):
            left,right=np.searchsorted(axis,[lo[j],hi[j]])
            options.append((right-left,j,left,right))
        _,j,a,b=min(options)
        ix=self.order[j][a:b]
        ix=ix[self.flags[ix]!=2]
        for k in range(3):
            if k!=j and len(ix):
                x=self.surface[ix,k]
                ix=ix[(x>=lo[k])&(x<=hi[k])]
        if not len(ix):
            return
        tree=cKDTree(points,leafsize=32,balanced_tree=False,compact_nodes=False)
        for state,radius in ((0,.100),(1,.003)):
            sel=ix[self.flags[ix]==state]
            if not len(sel):
                continue
            for start in range(0,len(sel),100000):
                ids=sel[start:start+100000]
                distance=tree.query(self.surface[ids],distance_upper_bound=math.nextafter(radius,math.inf),
                                    workers=1)[0]
                if state==0:
                    self.flags[ids[distance<=.1]]=1
                self.flags[ids[distance<=.003]]=2


def wilson(h,n):
    p=h/n
    z=1.95996398454
    c=p+z*z/(2*n)
    w=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))
    return [100*(c+i*w)/(1+z*z/n) for i in (-1,1)]


def tally(hit):
    def one(row):
        result={}
        for tag,state in (('3mm',2),('100mm',1)):
            n=int((row>=state).sum())
            result[tag]=dict(hits=n,percent=100*n/N,wilson95=wilson(n,N))
        return result
    return [one(a) for a in hit.flags.reshape(len(SEEDS),N)]


def run(root,mesh):
    start=time.monotonic()
    summary=json.loads((root/'summary.json').read_text())
    count=summary['points']
    total=summary['merged_points']
    require(0<count<=total and total==count+summary['mobile_points'],'Invalid acquisition count')
    vertices,faces=igl.read_triangle_mesh(str(mesh))
    draws=np.empty((len(SEEDS)*N,3),dtype='<f8')
    result=[]
    for i,seed in enumerate(SEEDS):
        rows,area=samples(vertices,faces,seed)
        draws[i*N:(i+1)*N]=rows
        result.append(dict(seed=seed,samples=N,sample_sha256=hashlib.sha256(rows).hexdigest(),
                           area_m2=area,draw='reflected' if seed==42 else 'sqrt'))
    hit=Hits(draws)
    raw=hashlib.sha256()
    if __package__:
        from .stream_storage import merged_output,xyz_block
    else:
        from stream_storage import merged_output,xyz_block
    cloud=merged_output(root)
    with cloud.open('rb') as stream:
        header=[]
        for _ in range(24):
            line=stream.readline(4096)
            raw.update(line)
            if not line.startswith(b'comment'):
                header.append(line.strip().decode())
            if line.strip()==b'end_header':
                break
        require(header==['ply','format binary_little_endian 1.0',f'element vertex {total}',
                         'property float x','property float y','property float z','end_header'],'Wrong XYZ format')
        require(cloud.stat().st_size==stream.tell()+12*total,'Unexpected length')
        consumed=0
        for stage,end in [('fixed',count),('merged',total)]:
            while consumed<end:
                n=min(BLOCK,end-consumed)
                xyz=xyz_block(stream,n)
                require(np.isfinite(xyz).all(),'Invalid XYZ')
                raw.update(xyz)
                hit.add(xyz)
                consumed+=n
                if consumed in (10_000_000,60_000_000,200_000_000,400_000_000):
                    hit.refresh()
                if consumed==1_000_000 or consumed%50_000_000==0:
                    print(datetime.now(),consumed,'points examined, seconds',round(time.monotonic()-start,2),flush=True)
            for rec,values in zip(result,tally(hit)):
                rec[stage]=values
        require(not stream.read(1),'Extra vertices')
    require(raw.hexdigest()==summary['merged_sha256'],'Merged SHA mismatch')
    for rec in result:
        rec['gain_pp']={k:(v['hits']-rec['fixed'][k]['hits'])/10000 for k,v in rec['merged'].items()}
    elapsed=time.monotonic()-start
    return dict(time=datetime.now().astimezone().isoformat(),run=root.name,merged_sha256=raw.hexdigest(),
                summary_sha256=digest(root/'summary.json'),mesh_sha256=digest(mesh),
                fixed_count=count,merged_count=total,draws=result,elapsed_s=round(elapsed,3),
                method='Uniform area, all faces, inclusive 3 and 100 mm. Fixed prefix then complete PLY. '
                       'No admissible hit can be affected by excluding >100 mm. No RMS recalculation.')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for arg in ('run','mesh','output'):
        p.add_argument(arg,type=Path)
    args=p.parse_args()
    report=run(args.run,args.mesh)
    with args.output.open('x',encoding='utf8') as fp:
        json.dump(report,fp,allow_nan=False,indent=2)
    require(report==json.loads(args.output.read_text()),'Readback mismatch')
    print(json.dumps(report,indent=2))
