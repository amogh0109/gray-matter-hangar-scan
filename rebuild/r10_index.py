"""Build navigation, exact measured anchors and registration from the R10 stream."""
import hashlib
import math
import shutil
import numpy as np
from scipy.ndimage import convolve
from . import r08_plan as old
from .r08_nav import observations,read
from .r08_capture import require,digest,save
from .r08_registration import Reference
from .r09_plan import refine
from .r10_evidence import iter_xyz
from .merged_stream import header
from pathlib import Path

FLOOR=8<<30


def prioritize(manifest,patches,progress=print):
    """Rank reachable patches with the same native-density probe as fixed planning."""
    from .r09_deficiency import predicted,shortlist
    from .r10_detail import neighborhoods
    from .r09_density_probe import support
    score,spacing,frontier=predicted(patches,manifest)
    ids=shortlist(patches,score,96)
    models={s['id']:s for s in manifest['stations']}
    metrics=[]
    centers=patches['xyz'][ids]
    patches['priority']=.05+score*.025
    patches['native_deficient']=np.zeros(len(score),bool)
    for i,center,(p,h,n) in zip(ids,centers,neighborhoods(manifest,centers),strict=True):
        metric=support(center,p,h,n,models)
        metrics.append(dict(index=i,row=int(patches['rows'][i]),**metric))
        if metric['status']!='measured planar support proxy':
            continue
        if metric['q90_nearest_m']>.003:
            patches['native_deficient'][i]=True
            patches['priority'][i]+=20+15*metric['native_density_urgency']
        else:
            patches['priority'][i]*=.2
    progress(f"Rover native deficiency probes {len(metrics)}, actionable {int(patches['native_deficient'].sum())}")
    return metrics


def support(manifest):
    folder=Path(manifest['stages'][0]['root'])
    raw=read(folder/'run.json')
    seal=read(folder/'fixed-stage.json')['sha256']
    log=[]
    clear,ids=old.clearance(observations(folder,raw,log))
    require(all(seal[f"evidence/S{x['id']:02}.npz"]==x['measurement_sha256'] for x in log),
            'Navigation evidence changed')
    path=folder/'evidence/mobile_support.npz'
    require(digest(path)==seal['evidence/mobile_support.npz'],'Changed navigation support')
    with np.load(path,allow_pickle=False) as f:
        require(ids==f['sids'].tolist(),'Unexpected support heads')
        clear &= (f['mask']!=0).all(axis=2)
    return clear,log


def build(manifest,folder,progress=print,*,probe=False,reserve_extra=0):
    """One verified read of full and window rows; no duplicate full XYZ file."""
    folder=Path(folder)
    clear,nav_log=support(manifest)
    cells=math.prod(old.SHAPE3)
    counts=np.zeros(cells,np.uint32)
    masks=np.zeros(cells,np.uint32)
    residual=np.full(cells,np.inf,'f4')
    rows=np.full(cells,-1,np.int64)
    selected=np.empty((cells,3),'<f4')
    occupied=np.zeros(old.SHAPE,bool)
    display=[]
    obstacle=[]
    total=manifest['points']
    stride=max(1,(total+11999999)//12000000)
    sample=np.empty(((total+stride-1)//stride,3),'<f4')
    sample_rows=np.arange(0,total,stride,dtype=np.int64)
    written=0
    sha=hashlib.sha256(header(total))
    blocks=[]
    for s in manifest['stations']:
        eye=np.array(s['xyz'])
        if eye[2]-1.65<old.STOW_SCREEN:
            x,y=old._grid(eye[:2])
            occupied[max(0,x-4):x+5,max(0,y-4):y+5]=True
    for offset,p,span in iter_xyz(manifest):
        sha.update(p)
        blocks.append([offset,len(p),hashlib.sha256(p).hexdigest()])
        low=p[p[:,2]<=old.STOW_SCREEN]
        if len(low):
            ij=old._grid(low[:,:2])
            valid=((ij>=0)&(ij<old.SHAPE)).all(1)
            occupied[tuple(ij[valid].T)]=True
        k=np.arange(-offset%stride,len(p),stride)
        q=p[k]
        stop=written+len(q)
        require(np.array_equal(sample_rows[written:stop],offset+k),'Registration sample order')
        sample[written:stop]=q
        written=stop
        # All measured endpoints constrain travel; the sampled subset only
        # constructs a finite planning/registration index.
        coarse=np.arange(-offset%old.STRIDE,len(p),old.STRIDE)
        points=p[coarse]
        ijk=np.floor((points+old.OFF)/old.VOXEL).astype(int)
        valid=((ijk>=0)&(ijk<old.SHAPE3)).all(1)
        keys=np.ravel_multi_index(ijk[valid].T,old.SHAPE3)
        index,first,n=np.unique(keys,return_index=True,return_counts=True)
        rows[index]=offset+coarse[valid][first]
        selected[index]=points[valid][first]
        counts[index]+=n.astype(np.uint32)
        masks[index]|=np.uint32(1<<(span['id']-1))
        residual[index]=np.minimum(residual[index],span['planeRmsM'])
        obstacle.append(points[::4][points[::4,2]<5.])
        display_stride=max(1,math.ceil(total/420000))
        display.append(p[-offset%display_stride::display_stride].copy())
        if offset+len(p)==span['offset']+span['points']:
            progress(f"Fixed span {span['kind']} S{span['id']:02} through {offset+len(p):,}")
    require(written==len(sample),'Incomplete reference view')
    occupied[:11]=True;occupied[-11:]=True;occupied[:,:11]=True;occupied[:,-11:]=True
    x,y=old._grid(np.array([35.4,24.]))
    occupied[x:,y:]=True
    edge=1.-convolve((counts.reshape(old.SHAPE3)>0).astype(np.uint8),np.ones((3,3,3),np.uint8),mode='constant')/27.
    used=np.flatnonzero((counts>0)&(rows>=0))
    require(len(used)>0,'No measured planning anchors')
    views=np.array([int(v).bit_count() for v in masks[used]])
    spacing=old.VOXEL/np.sqrt(np.maximum(counts[used].astype(float)*old.STRIDE,1))
    priority=1/np.sqrt(views)+edge.ravel()[used]+np.minimum(2,spacing/.003)*.5+np.minimum(2,residual[used]/.003)*.5
    coarse=dict(xyz=selected[used].copy(),rows=rows[used],sources=masks[used],views=views,
        priority=priority,spacing_m=spacing,fit_m=residual[used],counts=counts[used],frontier=edge.ravel()[used],
        clear=clear,occupied=occupied,landmarks=np.concatenate(obstacle),display=np.concatenate(display),
        total=total,stride=old.STRIDE)
    patches=refine(coarse,sample,sample_rows,stride,manifest['spans'])
    if probe:
        metrics=prioritize(manifest,patches,progress)
        save(folder/'native-deficiency.json',dict(metrics=metrics,
             ranking='Measured local native neighbor support, no independent scoring'))
    # Keep the common floor even when an unknown uploaded shape produces a
    # larger navigation index. The PLY itself remains a streamed representation.
    stored=sum(np.asarray(value).nbytes for value in patches.values())
    require(shutil.disk_usage(folder).free>=FLOOR+reserve_extra+stored+4_000_000,
            'Measured navigation index would breach the volume reserve')
    np.savez(folder/'mission.npz',**patches)
    save(folder/'fixed-index.json',dict(points=total,sha256=sha.hexdigest(),blocks=blocks,
         manifest_sha256=digest(folder/'run.json')))
    reference=Reference.__new__(Reference)
    reference.compact=True
    reference.n=total
    reference.offset=len(header(total))
    reference.sha=sha.hexdigest()
    reference.index=sample[np.argsort(sample[:,0])]
    reference.index.flags.writeable=False
    reference.folder=folder.resolve()
    reference.manifest=hashlib.sha256((folder/'run.json').read_bytes()).digest()
    reference.signature=reference._signature()
    reference.validate(folder)
    return reference,patches,sample,sample_rows
