"""Measured-only mobile controller. No object, score or simulation transforms."""
import math
from contextlib import nullcontext
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt, convolve
from scipy.spatial import cKDTree
from scipy.sparse.csgraph import dijkstra

from .mobile import _graph, _grid, HALF, SHAPE, STEP, LAUNCH
from .mobile_clearance import _pass_through, checked_ids
from .mobile_gaps import _measured_rows
from .mobile_rig import RADIUS as AXLE
from .r08_robot import REACH, DECK_Z
from .r08_mount import TOOL_T_OPTICAL

# Navigation and search budgets, not hardware specifications. The arm solver and
# the physical interval checker must approve a configuration before exposure.
VOXEL=.4
SHAPE3=(200,180,78)
OFF=np.array([40.,36.,0.])
STOW_SCREEN=2.1
RADIUS=1.1
STRIDE=128
MAX_RAY=REACH+np.linalg.norm(TOOL_T_OPTICAL[:3,3])+2.70


def clearance(observations, *, height=STOW_SCREEN):
    """Evidence of ray travel through each sampled stowed-height column.
    A missed/invalid ray cannot clear a volume. Positive only, no filled holes.
    """
    levels=np.arange(.1,height+.099,.2)
    grid=np.indices(SHAPE).reshape(2,-1).T
    xyz=np.column_stack([np.repeat(grid*STEP-HALF,len(levels),axis=0),
                         np.tile(levels,len(grid))])
    clear=np.zeros(len(xyz),bool)
    used=[]
    for sid,obs in observations:
        used.append(sid)
        ids=np.flatnonzero(~clear)
        for b in range(0,len(ids),60000):
            pick=ids[b:b+60000]
            clear[pick]=_pass_through(xyz[pick],obs)
    checked_ids(used)
    return clear.reshape(*SHAPE,len(levels)).all(2),used


def measure(cloud,spans,supported,*,stride=STRIDE,compact=False,progress=None,observe_block=None):
    """Bounded spatial index, one actual vertex per cell, full XYZ row preserved.
    Ordered spans are measured id, xyz, points and planeRmsM for each exposure.
    """
    cloud=Path(cloud)
    if compact:
        from .r08_compact import iter_xyz,load
        if cloud.exists():
            raise ValueError('Ambiguous compact and physical PLY')
        n=load(cloud.parent)['points']
        batches=iter_xyz(cloud.parent,chunk=500000)
        selected=np.empty((math.prod(SHAPE3),3),'<f4')
    else:
        n,offset=_measured_rows(cloud)
    if not len(spans) or sum(s['points'] for s in spans)!=n or stride<1:
        raise ValueError("Unreconciled measured rows")
    checked_ids(dict.fromkeys(s['id'] for s in spans))
    total=math.prod(SHAPE3)
    counts=np.zeros(total,np.uint32)
    masks=np.zeros(total,np.uint32)
    residual=np.full(total,np.inf,'f4')
    rows=np.full(total,-1,np.int64)
    occupied=np.zeros(SHAPE,bool)
    display=[]
    obstacle=[]
    cursor=0
    with (nullcontext() if compact else cloud.open('rb')) as stream:
        if not compact:
            stream.seek(offset)
        for s in spans:
            sid=s['id']
            rms=float(s['planeRmsM'])
            eye=np.asarray(s['xyz'],float)
            if eye.shape!=(3,) or not np.isfinite(eye).all() or not 0<=rms<.1:
                raise ValueError("Missing measured station estimate")
            if eye[2]-1.65<STOW_SCREEN:
                ix,iy=_grid(eye[:2])
                occupied[max(0,ix-4):ix+5,max(0,iy-4):iy+5]=True
            end=cursor+s['points']
            while cursor<end:
                take=min(500000,end-cursor)
                p=next(batches) if compact else np.fromfile(stream,dtype='<f4',count=3*take).reshape(take,3)
                if p.shape!=(take,3) or p.dtype!='<f4' or not np.isfinite(p).all():
                    raise ValueError('Nonfinite PLY return')
                if observe_block is not None:
                    observe_block(cursor,p)
                # Use every low measured endpoint to veto base travel.
                low=p[p[:,2]<=STOW_SCREEN]
                if len(low):
                    ij=_grid(low[:,:2])
                    valid=((ij>=0)&(ij<SHAPE)).all(1)
                    occupied[tuple(ij[valid].T)]=True
                delta=np.arange((-cursor)%stride,take,stride)
                q=p[delta]
                ijk=np.floor((q+OFF)/VOXEL).astype(int)
                valid=((ijk>=0)&(ijk<SHAPE3)).all(1)
                ids=np.ravel_multi_index(ijk[valid].T,SHAPE3)
                idx,first,freq=np.unique(ids,return_index=True,return_counts=True)
                rows[idx]=cursor+delta[valid][first]
                if compact:
                    selected[idx]=q[valid][first]
                counts[idx]+=freq.astype(np.uint32)
                masks[idx]|=np.uint32(1<<(sid-1))
                residual[idx]=np.minimum(residual[idx],rms)
                # Obstacle index only. Motion checker always uses full scene.
                obstacle.append(q[::4][q[::4,2]<5.])
                display.append(p[(-cursor)%max(1,math.ceil(n/420000))::max(1,math.ceil(n/420000))].copy())
                cursor+=take
            if progress:
                progress(f'S{sid:02} through measured vertex {cursor:,}')
        if compact and next(batches,None) is not None:
            raise ValueError('Unexpected additional measured spans')
    occupied[:11]=True
    occupied[-11:]=True
    occupied[:,:11]=True
    occupied[:,-11:]=True
    x,y=_grid(np.array([35.4,24.]))
    occupied[x:,y:]=True
    observed=counts.reshape(SHAPE3)>0
    edge=1.-convolve(observed.astype(np.uint8),np.ones((3,3,3),np.uint8),mode='constant')/27.
    ii=np.flatnonzero((counts>0)&(rows>=0))
    if not len(ii):
        raise ValueError('No observed surfaces for inspection')
    # Read exact measured rows. No center points are used as scan targets.
    if compact:
        xyz=selected[ii].copy()
        del selected
    else:
        mm=np.memmap(cloud,dtype='<f4',mode='r',offset=offset,shape=(n,3))
        xyz=mm[rows[ii]].copy()
        del mm
    views=np.array([int(v).bit_count() for v in masks[ii]])
    # Sampling scale as an urgency cue only, never an area estimate.
    spacing=VOXEL/np.sqrt(np.maximum(counts[ii].astype(float)*stride,1))
    priority=(1/np.sqrt(views)+edge.ravel()[ii]+np.minimum(2,spacing/.003)*.5+
              np.minimum(2,residual[ii]/.003)*.5)*np.minimum(1.,counts[ii]/4.)
    if supported.shape!=SHAPE or supported.dtype!=bool:
        raise ValueError('Invalid navigation support')
    return dict(xyz=xyz,rows=rows[ii],sources=masks[ii],views=views,priority=priority,
                spacing_m=spacing,fit_m=residual[ii],counts=counts[ii],frontier=edge.ravel()[ii],
                clear=supported,occupied=occupied,landmarks=np.concatenate(obstacle),
                display=np.concatenate(display),total=n,stride=stride)


def route(safe,estimate):
    start=_grid(estimate[:2])
    if np.any(start<0) or np.any(start>=SHAPE) or not safe[tuple(start)]:
        return None
    node=int(np.ravel_multi_index(start,SHAPE))
    cost,prev=dijkstra(_graph(safe),directed=False,indices=node,return_predecessors=True)
    return node,cost.reshape(SHAPE),prev


def extract(paths,cell):
    node,cost,prev=paths
    if not np.isfinite(cost[tuple(cell)]):
        raise ValueError("Unsupported route")
    ids=[int(np.ravel_multi_index(cell,SHAPE))]
    while ids[-1]!=node:
        k=int(prev[ids[-1]])
        if k<0 or len(ids)>cost.size:
            raise ValueError("Disconnected route")
        ids.append(k)
    return np.array(np.unravel_index(ids[::-1],SHAPE)).T*STEP-HALF


class Mission:
    """Every failed view requires a new bearing. Only measured corroboration closes a goal."""
    def __init__(self,index):
        self.index=index
        self.occupied=index['occupied'].copy()
        self.rows=index['rows']
        self.tree=cKDTree(index['xyz'])
        self.done=np.zeros(len(self.rows),bool)
        self.retries={}
        self.log=[]
        self.seen=[]
        self.obstacles=cKDTree(index['landmarks'])
        self.angles=np.arange(24)*math.pi/12
        self.ring=np.column_stack([np.cos(self.angles),np.sin(self.angles)])
        self.ring=np.vstack([d*self.ring for d in (1.25,1.6,2.0,2.45,2.9,3.35)])

    def safe(self):
        return distance_transform_edt(self.index['clear']&~self.occupied)*STEP>RADIUS

    def observe(self,estimate,points):
        """Add only measured local obstacles. Never use missing data as clearance."""
        if not len(points):
            return False
        x,y,yaw=estimate
        c,s=math.cos(yaw),math.sin(yaw)
        local=np.asarray(points)
        cells=_grid(local[:,:2]@np.array([[c,s],[-s,c]])+[x,y])
        cells=cells[((cells>=0)&(cells<SHAPE)).all(1)]
        idx=tuple(cells.T)
        changed=bool((~self.occupied[idx]).any())
        self.occupied[idx]=True
        return changed

    def choose(self,estimate,reason="initial"):
        safe=self.safe()
        paths=route(safe,estimate)
        if paths is None:
            self.log.append(dict(reason=reason,result='hold: unsupported starting footprint'))
            return None
        a=self.index['xyz']
        dz=a[:,2]-(AXLE+DECK_Z)
        remain=np.flatnonzero(~self.done&(abs(dz)<MAX_RAY))
        if not len(remain):
            return None
        distance=np.linalg.norm(a[remain,:2]-estimate[:2],axis=1)
        # Prefer sightlines near the documented 1.3 m focus, with a bent arm.
        near=np.hypot(dz[remain],1.25)
        penalty=1+np.square(np.maximum(near-2.,0.)/.45)
        order=remain[np.argsort(-(self.index['priority'][remain]/((2.+distance)*penalty)),kind='stable')]
        choice=None
        best=-np.inf
        for i in order:
            row=int(self.rows[i])
            tried=self.retries.get(row,[])
            if len(tried)>=3:
                continue
            aim=a[i]
            c=_grid(aim[:2]+self.ring)
            c=c[((c>=0)&(c<SHAPE)).all(1)]
            c=c[np.isfinite(paths[1][tuple(c.T)])]
            if not len(c):
                continue
            xy=c*STEP-HALF
            delta=aim[:2]-xy
            bearings=np.arctan2(delta[:,1],delta[:,0])
            distance3=np.hypot(np.linalg.norm(delta,axis=1),dz[i])
            valid=distance3<=MAX_RAY
            for yaw in tried:
                valid &= np.cos(bearings-yaw)<.80
            if not valid.any():
                continue
            cost=paths[1][tuple(c.T)]
            score=self.index['priority'][i]/(1+cost+2*abs(distance3-2.))
            score[~valid]=-np.inf
            j=int(score.argmax())
            if score[j]>best:
                best=score[j]
                path=extract(paths,c[j])
                choice=dict(row=row,aim=aim.tolist(),xy=xy[j].tolist(),yaw=float(bearings[j]),
                            path=path.tolist(),travel_m=float(cost[j]),views=int(self.index['views'][i]),
                            priority=float(self.index['priority'][i]),attempt=len(tried)+1)
            if choice is not None and best>.0001:
                break
        self.log.append(dict(reason=reason,result='planned' if choice else 'no reachable measured aims',
                             plan=choice))
        return choice

    def feedback(self,choice,record,points):
        """Inliers from newly acquired accepted views only. No area inference."""
        p=np.asarray(points)
        if bool(record['accepted']) and (p.shape!=(record['points'],3) or not np.isfinite(p).all()):
            raise ValueError('Inconsistent measured support')
        self.retries.setdefault(choice['row'],[]).append(choice['yaw'])
        confirmed=0
        if record['accepted'] and len(p):
            tree=cKDTree(p)
            ids=np.asarray(self.tree.query_ball_point(choice['aim'],1.),int)
            # 30 mm neighborhood is a reacquisition check, never the 3 mm metric.
            dist=tree.query(self.index['xyz'][ids],k=3,distance_upper_bound=.03)[0]
            observed=ids[np.isfinite(dist).all(1)]
            self.done[observed]=True
            confirmed=len(observed)
            self.seen.append(p[::max(1,len(p)//20000)].copy())
        self.log.append(dict(reason='accepted depth' if record['accepted'] else record['reason'],
                             row=choice['row'],confirmed=confirmed))
        return confirmed

    def arm_paths(self,robot,choice,pose,q):
        """Candidate moving-link trajectories in a planning model without scene truth."""
        ids=self.obstacles.query_ball_point([pose[0],pose[1],1.1],3.4)
        obstacles=self.index['landmarks'][ids]
        if self.seen:
            obstacles=np.concatenate([obstacles,*self.seen])
        for goal in robot.aim(np.asarray(choice['aim']),pose,seed=q,optical=True):
            path=robot.trajectory(q,goal,pose,obstacles)
            if path.get('status')=='OK' and path.get('samples'):
                yield path
