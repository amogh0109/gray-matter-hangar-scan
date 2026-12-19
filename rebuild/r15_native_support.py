"""Indexed native MR130 support queries and reachable measured patch selection."""
from functools import lru_cache
from pathlib import Path
import hashlib
import json
import time
import numpy as np
from scipy.spatial import cKDTree
from .r08_optical import slopes,W,H,NEAR,FAR
from .r08_sensor import recover
from .r09_store import measured
from .r14_wrist_support import intersection


@lru_cache(maxsize=1)
def tiles():
    # All native calibrated slopes participate in exact tile envelopes.
    size=16
    a=slopes().reshape(H//size,size,W//size,size,2)
    low=a.min((1,3)).reshape(-1,2).astype(float)
    high=a.max((1,3)).reshape(-1,2).astype(float)
    mid=(low+high)/2
    return size,low,high,cKDTree(mid),float(np.linalg.norm((high-low)/2,axis=1).max())


def native_pixels(local,radius=.00302):
    """Conservative angular tiles for all rays possibly within 3 mm of probes."""
    q=np.asarray(local,float)
    q=q[q[:,2]>radius]
    if not len(q):return np.empty(0,np.uint32)
    size,low,high,tree,half=tiles()
    qxy=q[:,:2];z=q[:,2,None]
    edges=np.stack([(qxy+dx*radius)/(z+dz*radius) for dx in (-1,1) for dz in (-1,1)])
    lo=edges.min(0);hi=edges.max(0);mid=(lo+hi)/2
    nearby=tree.query_ball_point(mid,np.linalg.norm((hi-lo)/2,axis=1)+half+1e-10)
    selected=set()
    for i,ids in enumerate(nearby):
        ids=np.asarray(ids,int)
        selected.update(ids[((high[ids]>=lo[i])&(low[ids]<=hi[i])).all(1)])
    if not selected:return np.empty(0,np.uint32)
    a=np.array(sorted(selected),np.int64);r,c=np.divmod(a,W//size)
    offset=np.arange(size)[:,None]*W+np.arange(size)[None,:]
    return np.sort((r[:,None]*size*W+c[:,None]*size+offset.ravel()).ravel().astype(np.uint32))


def add_frame(support,job,i,frame):
    """Update support from verified native accepted pixels, not ideal depth."""
    probes=support['probes'];d=support['distance_m'];T=np.asarray(frame['estimated_world_T_camera'])
    selected=np.flatnonzero((d>.003)&intersection(probes,T))
    if not len(selected):return 0,0,False
    depth,ids=measured(job/'motion',i,frame)
    pixels=native_pixels((probes[selected]-T[:3,3])@T[:3,:3])
    j=np.searchsorted(ids,pixels);valid=j<len(ids);pixels=pixels[valid];j=j[valid]
    pixels=pixels[ids[j]==pixels]
    if len(pixels):
        xyz=recover(pixels,depth,T)
        distance=cKDTree(xyz).query(probes[selected],distance_upper_bound=.003)[0]
        before=int(np.count_nonzero(d[selected]>.003))
        d[selected]=np.minimum(d[selected],distance)
        return before-int(np.count_nonzero(d[selected]>.003)),len(pixels),True
    return 0,0,True


def add_archive(support,jobs,manifest_sha,progress=print):
    """Read only same-scene accepted native frames; preserve source identities."""
    sources=list(support.get('archive_sources',[]));logs=[]
    known={r['fusion_sha256'] for r in sources}
    for job in map(Path,jobs):
        raw=(job/'motion/fusion.json').read_bytes();sha=hashlib.sha256(raw).hexdigest()
        if sha in known:continue
        fixed_sha=hashlib.sha256((job/'fixed/run.json').read_bytes()).hexdigest()
        if fixed_sha!=manifest_sha:raise ValueError('Changed fixed reference for wrist support')
        f=json.loads(raw);seen=used=closed=pixels=0;start=time.monotonic()
        for i,frame in enumerate(f['frames']):
            if not frame['accepted']:continue
            seen+=1
            if frame!=json.loads((job/'motion/mr130'/f'{i:05d}.json').read_bytes()):
                raise ValueError('Changed accepted frame receipt')
            gain,n,read=add_frame(support,job,i,frame);closed+=gain;pixels+=n;used+=read
        if seen!=f['accepted_frames']:raise ValueError('Changed accepted population')
        source=dict(job=str(job),fusion_sha256=sha,accepted=seen,neighborhood_frames_read=used,
                    fixed_manifest_sha256=fixed_sha,closed=closed,native_pixels_examined=pixels,
                    elapsed_s=time.monotonic()-start,compatibility='exact')
        known.add(sha);sources.append(source);logs.append(source);progress(source)
    support['archive_sources']=sources
    return logs


def reachable_candidates(index,diagnostics,old_ids,base,count=64):
    """Select distinct native-confirmed holes near measured clear routes."""
    from . import r08_plan as nav
    from .r08_robot import DECK_Z,REACH
    from .r08_mount import TOOL_T_OPTICAL
    from .r08_optical import CFG
    mission=nav.Mission(index);routes=nav.route(mission.safe(),np.asarray(base,float))
    if routes is None:return []
    seen=set(map(int,old_ids));row_ids={int(r):i for i,r in enumerate(index['rows'])}
    result=[]
    reach=REACH+np.linalg.norm(TOOL_T_OPTICAL[:3,3]);noise=CFG['noise']
    for r in diagnostics:
        i=row_ids.get(r['row'])
        if i is None or i in seen or not r.get('combined_holes'):continue
        p=index['xyz'][i];normal=np.asarray(r['normal']);cells=np.unique(nav._grid(p[:2]+mission.ring),axis=0)
        cells=cells[((cells>=0)&(cells<np.asarray(nav.SHAPE))).all(1)]
        cost=routes[1][tuple(cells.T)];valid=np.isfinite(cost);cells=cells[valid];cost=cost[valid]
        if not len(cells):continue
        xyz=np.column_stack((cells*nav.STEP-nav.HALF,np.full(len(cells),DECK_Z)))
        delta=p-xyz;distance=np.linalg.norm(delta,axis=1)
        # Exact IK and orientation remain the controller's responsibility.
        standoff=np.maximum(CFG['focus_m'],distance-reach)
        incidence=abs(delta@normal)/np.maximum(distance,1e-9)
        feasible=(standoff<=FAR)&(abs(distance-standoff)<=reach)&(incidence>.20)
        sigma=np.interp(standoff,noise['z_m'],noise['point_sigma_mm'])
        quality=incidence/(1+sigma/3)/(1+cost/12)
        quality[~feasible]=0
        if quality.max()<=0:continue
        k=int(np.argmax(quality));merit=r['combined_holes']/r['probes']*quality[k]
        result.append(dict(index=i,row=int(r['row']),priority=float(merit),estimated_standoff_m=float(standoff[k]),
                           estimated_incidence=float(incidence[k]),estimated_route_m=float(cost[k]),
                           estimated_base_xy=xyz[k,:2].tolist(),measured_holes=int(r['combined_holes'])))
    result.sort(key=lambda r:(-r['priority'],r['row']));out=[];occupied=set()
    for r in result:
        tile=tuple(np.floor(index['xyz'][r['index']]/.65).astype(int))
        if tile not in occupied:
            out.append(r);occupied.add(tile)
        if len(out)>=count:break
    return out


def fresh_support(manifest,index,choices,manifest_sha,jobs,progress=print):
    """One batched native block read; add only measured-consistent plane probes."""
    from .r10_detail import neighborhoods
    from .r14_wrist_support import plane_probes
    ids=np.asarray([r['index'] for r in choices],int)
    if not len(ids):raise ValueError('No reachable native-confirmed choices')
    pts=[];norm=[];owners=[];distance=[];sigmas=[]
    for i,(p,h,unknown) in zip(ids,neighborhoods(manifest,index['xyz'][ids]),strict=True):
        r=plane_probes(index['xyz'][i],p,unknown)
        if r is None:continue
        probes,n,d=r;offset=(p-index['xyz'][i])@n;med=np.median(offset)
        near=abs(offset-med)<.006
        head_offsets=[np.median(offset[near&(h==sid)]) for sid in np.unique(h) if (near&(h==sid)).sum()>=5]
        if len(head_offsets)>1 and np.ptp(head_offsets)>.003:continue
        local_sigma=1.4826*np.median(abs(offset[near]-med))
        pts.append(probes);norm.append(np.broadcast_to(n,probes.shape));owners.append(np.full(len(d),i,int));distance.append(d)
        sigmas.append(np.full(len(d),local_sigma))
    if not pts:raise ValueError('No reliable new native tangent supports')
    support=dict(probes=np.concatenate(pts),normals=np.concatenate(norm),patch_index=np.concatenate(owners),
                 fixed_distance_m=np.concatenate(distance),manifest_sha256=manifest_sha,local_normal_sigma_m=np.concatenate(sigmas))
    support['distance_m']=support['fixed_distance_m'].copy()
    progress(f'Native batched local support: {len(pts)} patches, {len(support["probes"])} probes')
    add_archive(support,jobs,manifest_sha,progress)
    return support
