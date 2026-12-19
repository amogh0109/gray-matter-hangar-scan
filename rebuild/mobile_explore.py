"""Online measured-space exploration. No simulator, truth or mesh dependencies."""
from pathlib import Path
import math
import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

from .mobile import (_graph, _grid, HALF, KEEP, SHAPE, STEP)
from .mobile_gaps import summarize, overhang_veto, SWEEP_CLEARANCE
from .mobile_clearance import fixed_support, checked_ids, measured_ids, evidence_files
from .mobile_rig import CAMERA, CONFIG

LEVELS = np.array([.10,.30,.50,.70])
RADIUS = SWEEP_CLEARANCE


class MeasuredMap:
    """Sampled positive ray support, with occupied cells taking precedence."""
    def __init__(self, out, proposal):
        cache=Path(out)/'mobile_map.npz'
        if cache.exists():
            with np.load(cache,allow_pickle=False) as z:
                self.occupied=z['occupied']
                self.landmarks=z['landmarks']
                self.overhang=z['overhang_veto'] if 'overhang_veto' in z else overhang_veto(self.landmarks)
            if self.occupied.shape!=SHAPE or self.occupied.dtype!=np.bool_:
                raise ValueError('Invalid measured footprint map')
            if self.overhang.shape!=SHAPE or self.overhang.dtype!=np.bool_:
                raise ValueError('Invalid measured overhead exclusion map')
        else:
            survey=summarize(Path(out)/'scan.ply')
            self.occupied,self.landmarks=survey['occupied'],survey['landmarks']
            self.overhang=survey['overhang']
        self.landmark_tree=cKDTree(self.landmarks[:,:2])
        self.landmark_xyz=cKDTree(self.landmarks)
        self.occupied[:11,:] = self.occupied[-11:,:] = True
        self.occupied[:,:11] = self.occupied[:,-11:] = True
        x,y = _grid(np.array([35.4,24.]))
        self.occupied[x:,y:] = True
        self.obstacle_votes = np.zeros(SHAPE,np.uint8)
        self.obstacle_time = np.full(SHAPE,-1.)
        mask = np.zeros(SHAPE,bool)
        mask[tuple(_grid(proposal).T)] = True
        # Restrict memory and compute to a band around the PLY-only proposal.
        # Outside this work area stays unknown.
        self.active = distance_transform_edt(~mask)*STEP < 8.
        cells = np.argwhere(self.active)
        xyz = np.column_stack((np.repeat(cells*STEP-HALF,4,axis=0),
                               np.tile(LEVELS,len(cells))))
        summary=Path(out)/'evidence/mobile_support.npz'
        if summary.exists():
            with np.load(summary,allow_pickle=False) as z:
                mask=z['mask']
                sids=checked_ids(z['sids'].tolist())
                expected=measured_ids(out)
                valid_bits=sum(1<<(sid-1) for sid in sids)
                if (mask.shape!=(*SHAPE,4) or mask.dtype not in (np.uint16,np.uint32) or
                        (expected is not None and sorted(sids)!=sorted(expected)) or
                        float(z['pitch_m'])!=STEP or valid_bits>np.iinfo(mask.dtype).max or
                        np.any(mask & np.uint32(0xffffffff ^ valid_bits))):
                    raise ValueError('Invalid measured support index')
                self.sources=[f'S{i:02}' for i in sids]
                free=(mask[self.active]!=0).ravel()
                self.index_info=dict(file='evidence/mobile_support.npz',
                      columns=z['columns'].tolist(),rows=z['rows'].tolist())
        else:
            files=evidence_files(out)
            free,self.sources = fixed_support([p for p in files if p.exists()],xyz)
            self.index_info=dict(file='per-station measured NPZs')
        self.missing = xyz[~free]
        self.tree = cKDTree(self.missing[:,:2])
        self.votes = np.zeros(len(self.missing),np.uint8)
        self.last_vote = np.full(len(self.missing),-1.)
        self.free = np.zeros((*SHAPE,4),bool)
        self.free[self.active] = free.reshape(-1,4)
        self.initial = self.stats()

    def route_evidence(self, proposal):
        """Reuse measured support instead of decoding per-station NPZs twice."""
        mask=(distance_transform_edt(self.free.all(axis=2))*STEP>RADIUS) & ~self.overhang
        unsupported=np.flatnonzero(~mask[tuple(_grid(proposal).T)])
        n=int(unsupported[0]) if len(unsupported) else len(proposal)
        return n,dict(sources=self.sources,clear_prefix_nodes=n,voxel_m=STEP,
                      reason='partial ray support' if len(unsupported) else 'sampled corridor observed',
                      map_initial=self.initial,index=self.index_info,
                      limitation='Discrete traversal cannot exclude thin hazards.')

    def sight_obstructions(self, xy, aim):
        """Return a soft occlusion cue from measured landmarks before the aim.

        Project from the nominal lens with the controller's lateral offset.
        The 4 cm tube is a navigation heuristic, never evidence of free space.
        """
        delta=aim[:2]-xy
        angle=np.arctan2(delta[:,1],delta[:,0])-np.arcsin(
            CAMERA[1]/np.maximum(.35,np.linalg.norm(delta,axis=1)))
        c,s=np.cos(angle),np.sin(angle)
        origin=np.column_stack((xy[:,0]+CAMERA[0]*c-CAMERA[1]*s,
                                xy[:,1]+CAMERA[0]*s+CAMERA[1]*c,
                                np.full(len(xy),CAMERA[2])))
        ray=aim-origin
        length=np.linalg.norm(ray,axis=1)
        near=CONFIG['sensors'][0]['range_m'][0]
        # Disregard the last 20 cm, the same neighborhood as inspection feedback.
        dist=near+np.linspace(0.,1.,96)*np.maximum(length[:,None]-.20-near,0.)
        samples=origin[:,None,:]+ray[:,None,:]*(dist/np.maximum(length[:,None],1.e-6))[:,:,None]
        gap=self.landmark_xyz.query(samples,distance_upper_bound=.04)[0]
        return np.sum(np.isfinite(gap),axis=1)

    def overlap(self, xy, aim):
        """Count dispersed measured anchors in the interior of a candidate depth image.

        This is a projection heuristic. Sparse points cannot establish visibility.
        Count at most one return per angular bin to limit density bias.
        """
        theta=math.atan2(aim[1]-xy[1],aim[0]-xy[0])
        c,s=math.cos(theta),math.sin(theta)
        ids=self.landmark_tree.query_ball_point(xy,4.5)
        if not ids:
            return 0
        p=self.landmarks[ids]
        dx,dy=(p[:,:2]-xy).T
        depth=c*dx+s*dy-CAMERA[0]
        lateral=-s*dx+c*dy-CAMERA[1]
        height=p[:,2]-CAMERA[2]
        h,v=np.tan(np.deg2rad(CONFIG['sensors'][0]['fov_deg'])/2)*.9
        ok=((depth>.45)&(depth<2.8)&(np.abs(lateral)<depth*h)&(np.abs(height)<depth*v))
        cols=((lateral[ok]/depth[ok]/h+1)*12).astype(int)
        rows=((height[ok]/depth[ok]/v+1)*7).astype(int)
        return int(len(np.unique(24*rows+cols)))

    def stats(self):
        return dict(occupied_cells=int((self.occupied & self.active).sum()),
                    overhang_exclusions=int((self.overhang & self.active).sum()),
                    supported_samples=int(self.free.sum()),unknown_samples=int((self.votes<2).sum()),
                    newly_supported=int((self.votes>=2).sum()))

    def observe(self, estimate, rot, bundles, *, emergency=False, t=None, image=None):
        """Input is local measured segments under noisy estimated wheel odometry."""
        indices = np.asarray(self.tree.query_ball_point(estimate[:2],4.5),dtype=int)
        indices = indices[(self.votes[indices]<2)&(self.last_vote[indices]!=t)]
        local = self.missing[indices].copy()
        local[:,:2] = (local[:,:2]-estimate[:2])@rot
        passing = np.zeros(len(indices),bool)
        occupied = []
        for origin,hits in bundles:
            if not len(hits):
                continue
            near = hits[(hits[:,2]>.075)&(hits[:,2]<.90),:2]
            if len(near):
                occupied.append(near@rot.T+estimate[:2])
            if len(indices) and image is not None:
                # Reproject the clearance samples into the actual full native
                # exposure. No interpolated or resampled depths enter the map.
                w,h=CONFIG['sensors'][0]['resolution']
                fx,fy=np.array([w,h])/(2*np.tan(np.deg2rad(CONFIG['sensors'][0]['fov_deg'])/2))
                x,y,z=(local-origin).T
                u=np.floor(w/2-fx*y/np.maximum(x,.01)).astype(int)
                v=np.floor(h/2-fy*z/np.maximum(x,.01)).astype(int)
                inside=(u>=0)&(u<w)&(v>=0)&(v<h)&(x>.30)
                passing[inside] |= image[v[inside],u[inside]]*.001>x[inside]+.15
            elif len(indices):
                delta = hits-origin
                length = np.linalg.norm(delta,axis=1)
                vec = local-origin
                depth = np.linalg.norm(vec,axis=1)
                gap,ray = cKDTree(delta/length[:,None]).query(vec/np.maximum(depth[:,None],1e-8))
                passing |= (depth>.25)&(gap*depth<.075)&(length[ray]>depth+.15)
        self.votes[indices[passing]]+=1
        if t is not None:
            self.last_vote[indices[passing]]=t
        cleared = indices[passing & (self.votes[indices]==2)]
        if len(cleared):
            pts = self.missing[cleared]
            self.free[(*_grid(pts[:,:2]).T,np.rint((pts[:,2]-.1)/.2).astype(int))]=True
        if occupied:
            cells = _grid(np.concatenate(occupied))
            cells = cells[((cells>=0)&(cells<SHAPE)).all(axis=1)]
            # Advanced indexing counts at most one vote per frame per cell.
            ids = tuple(cells.T)
            increment=2 if emergency else (self.obstacle_time[ids]!=t).astype(np.uint8)
            self.obstacle_votes[ids] = np.minimum(2,self.obstacle_votes[ids]+increment)
            if t is not None:
                self.obstacle_time[ids]=t
            self.occupied[ids] |= self.obstacle_votes[ids]>=2

    def safe(self):
        return ~self.overhang & (distance_transform_edt(self.free.all(axis=2))*STEP>RADIUS)&(
            distance_transform_edt(~self.occupied)*STEP>=KEEP)

    def obstructed(self,xy):
        """Check known occupancy in the inflated route ahead between full plans."""
        if not len(xy):
            return False
        cells = _grid(np.asarray(xy))
        lo,hi=cells.min(0)-5,cells.max(0)+6
        obs=np.argwhere(self.occupied[lo[0]:hi[0],lo[1]:hi[1]])+lo
        return bool(len(obs) and np.any(np.linalg.norm(obs[:,None,:]-cells,axis=2)*STEP<KEEP))


class Explorer:
    """Repeatedly connect reachable inspections or an informative frontier."""
    def __init__(self, out, report):
        self.original = np.array(report['path'])
        self.map = MeasuredMap(out,self.original)
        self.jobs = [dict(index=s['index'],aim=s['aim'],xy=self.original[s['index']],
                          priority=s.get('priority',1.),attempts=[]) for s in report['stops']]
        self.repeated=False
        self.observed=set()
        self.previous_pose=None
        self.looks = []
        self.stalled_frontiers=set()
        self.veto=np.zeros(SHAPE,bool)
        self.log = report['replans']=[]
        self.views = report['exploration_views']=[]
        self.old = self.original
        self.status = 'Planning from measured clearance'
        self.report = report
        self.goal = None
        report['evidence']['map_initial']=self.map.initial

    def _view(self, job, cost):
        desired = job['xy']
        aim = np.asarray(job['aim'])
        grid = _grid(desired)
        # Sample alternatives on visible arcs, favoring a new bearing after a miss.
        angles = np.arange(32)*math.pi/16
        ring = np.stack([np.cos(angles),np.sin(angles)],axis=1)
        candidates = _grid(aim[:2]+np.vstack([ring*r for r in (1.85,2.2,2.55,2.95,3.25)]))
        candidates = np.vstack([grid,candidates])
        candidates = candidates[((candidates>=0)&(candidates<SHAPE)).all(1)]
        candidates = candidates[np.isfinite(cost[tuple(candidates.T)])]
        if not len(candidates):
            return
        xy = candidates*STEP-HALF
        delta = aim[:2]-xy
        sight = _grid(xy[:,None,:]+delta[:,None,:]*np.linspace(.22,.85,12)[None,:,None])
        # A positive return on a *viewing* ray can be the very surface we
        # need to inspect. Rank unobstructed bearings first, then the least
        # occluded new direction. Never change the safe travel graph.
        occlusion = self.map.occupied[tuple(sight.transpose(2,0,1))].sum(1)
        # Keep the actual measured aim inside the D435 vertical field.
        axial=np.linalg.norm(delta,axis=1)-CAMERA[0]
        visible = ((axial<2.98)&(abs(aim[2]-CAMERA[2]) < axial*math.tan(
            math.radians(CONFIG['sensors'][0]['fov_deg'][1]/2-2))))
        # Include sensor offset, sampled cell and guard reserve while aiming.
        # Favor goals with turning room even if a closer view has more anchors.
        clearance=distance_transform_edt(~self.map.occupied)[tuple(candidates.T)]*STEP
        visible &= clearance>=1.25
        score = cost[tuple(candidates.T)] + .4*np.linalg.norm(delta,axis=1)
        for tried in job['attempts']:
            shift = np.linalg.norm(xy-tried,axis=1)
            visible &= shift>=.95
            old = aim[:2]-tried
            visible &= (delta@old < .90*np.linalg.norm(delta,axis=1)*np.linalg.norm(old))
            score -= np.minimum(shift,2.5)*.55
        if visible.any():
            score[~visible]=np.inf
            bins=np.zeros(len(xy),int)
            # Use overlap to break near-cost ties. Long detours are expensive.
            for k in np.flatnonzero(visible & (score<=score.min()+4.)):
                bins[k]=self.map.overlap(xy[k],aim)
            score -= 2.25*np.log1p(bins/24.)
            intersections=np.zeros(len(xy),int)
            intersections[visible]=self.map.sight_obstructions(xy[visible],aim)
            # Treat a projected obstruction as one additional occupied sight bin.
            # A sparse or grazing return must never veto a reachable viewpoint.
            best=int((score+1.25*(occlusion+(intersections>=2))).argmin())
            job['sight_obstruction_samples']=int(intersections[best])
            job['occluded_bins']=int(occlusion[best])
            job['projected_anchor_bins']=int(bins[best])
            job['observed_clearance_m']=float(clearance[best])
            return candidates[best]

    def _frontier(self,cost,xy):
        # One distinct frontier per pending aim until a sweep expands the
        # verified footprint. A stalled map cannot induce an endless search.
        pending=[j for j in self.jobs if j['index'] not in self.stalled_frontiers]
        if not pending:
            return
        mask = self.map.active & ~self.map.free.all(axis=2) & ~self.map.occupied
        density = gaussian_filter(mask.astype(float),sigma=6)
        options = np.argwhere(np.isfinite(cost)&(density>.002))
        if not len(options):
            return
        loc = options*STEP-HALF
        job=min(pending,key=lambda j:np.linalg.norm(j['xy']-xy)-2*j['priority'])
        self.frontier_target=job['index']
        goal = job['xy']
        # Prefer an edge that advances toward the target, then unexplored sides.
        score = (np.linalg.norm(loc-goal,axis=1)+.30*cost[tuple(options.T)]-
                 np.minimum(2.,density[tuple(options.T)]*20))
        for prev in self.looks:
            score[np.linalg.norm(loc-prev,axis=1)<1.2]=np.inf
        if not np.isfinite(score).any():
            return
        best=score.argmin()
        pos=loc[best]
        ids=np.asarray(self.map.tree.query_ball_point(pos,3.15),dtype=int)
        unknown = self.map.missing[ids[self.map.votes[ids]<2]]
        delta = unknown[:,:2]-pos
        distance = np.linalg.norm(delta,axis=1)
        nearby = (distance>.95)&(distance<3.15)
        if not nearby.any():
            return
        # Choose direction maximizing new sampled volume in the forward camera.
        delta = delta[nearby]
        bearings = np.arctan2(delta[:,1],delta[:,0])
        headings = np.arange(24)*math.pi/12
        gain = (np.cos(bearings[:,None]-headings)>.80).sum(axis=0)
        yaw = float(headings[gain.argmax()])
        return options[best],yaw

    def veto_step(self,estimate,remaining):
        """Close the guarded approach, never manufacture occupied sensor returns."""
        here=_grid(estimate[:2])
        for cell in _grid(remaining):
            if np.any(cell!=here):
                self.veto[tuple(cell)]=True
                self.log[-1]['guarded_cell']=cell.tolist()
                return True
        return False

    def choose(self,estimate,t,reason):
        if not self.jobs:
            self.status='Finished measured inspection and retry search'
            return
        start=_grid(estimate[:2])
        safe=self.map.safe() & ~self.veto
        if not safe[tuple(start)]:
            self.status='Hold: no verified starting footprint after map update'
            return
        node=int(np.ravel_multi_index(start,SHAPE))
        cost,prev=dijkstra(_graph(safe),directed=False,indices=node,return_predecessors=True)
        cost=cost.reshape(SHAPE)
        # Re-rank after every acquisition using the new occupancy graph,
        # return-derived deficit and distance from the updated odometry.
        ranking=sorted(self.jobs,key=lambda j: (not j['attempts'],
            np.linalg.norm(j['xy']-estimate[:2])-2*j['priority']))
        for job in ranking:
            grid=self._view(job,cost)
            if grid is not None:
                delta=np.asarray(job['aim'][:2])-(grid*STEP-HALF)
                yaw=math.atan2(delta[1],delta[0])
                mode='alternate' if job['attempts'] or not np.array_equal(grid,_grid(job['xy'])) else 'inspect'
                self.goal=job
                break
            if job['attempts']:
                self.jobs.remove(job)
        else:
            if not self.jobs:
                self.status='Finished measured inspection and retry search'
                return
            frontier=self._frontier(cost,estimate[:2])
            if frontier is None:
                self.status='Hold: no further productive verified frontier for remaining aims'
                return
            grid,yaw=frontier
            mode='frontier'
            self.goal=None
            self.before_sweep=safe
        end=int(np.ravel_multi_index(grid,SHAPE))
        segment=[end]
        while segment[-1]!=node:
            segment.append(int(prev[segment[-1]]))
        route=np.stack(np.unravel_index(segment[::-1],SHAPE),axis=1)*STEP-HALF
        if len(route)==1:
            route=np.vstack([route,route])
        self.status={'frontier':'Scanning edge of observed space','inspect':'Approaching measured target',
                     'alternate':'Trying alternative viewpoint'}[mode]
        self.log.append(dict(time=round(t,4),reason=reason,mode=mode,
                             index=self.goal['index'] if self.goal else None,
                             aim=self.goal['aim'] if self.goal else None,
                             occluded_bins=self.goal.get('occluded_bins') if self.goal else None,
                             sight_obstruction_samples=self.goal.get('sight_obstruction_samples') if self.goal else None,
                             projected_anchor_bins=self.goal.get('projected_anchor_bins') if self.goal else None,
                             observed_clearance_m=self.goal.get('observed_clearance_m') if self.goal else None,
                             previous_path=self.old.round(5).tolist(),path=route.round(5).tolist(),
                             yaw=yaw,map=self.map.stats(),outcome='in progress'))
        self.old=route
        return route,yaw

    def update_depth(self, estimate, rotation, points):
        """Update only navigation utility from native depth. Never emit voxel representatives."""
        p=points[points[:,2]>.075]
        xy=p[:,:2]@rotation.T+estimate[:2]
        # Navigation bins, in odometry. Retain no XYZ for cloud creation.
        ids=np.floor((xy+HALF)/.05).astype(np.int64)
        cells=np.unique((ids[:,0]*2048+ids[:,1])*64+np.floor(p[:,2]/.05).astype(np.int64))
        count=len(self.observed)
        self.observed.update(cells.tolist())
        if self.previous_pose is None:
            kind='first'
        elif np.linalg.norm(estimate[:2]-self.previous_pose[:2])>.20:
            kind='relocated'
        elif abs(math.remainder(estimate[2]-self.previous_pose[2],2*math.pi))>.05:
            kind='rotated'
        else:
            kind='repeated'
        self.previous_pose=estimate.copy()
        if len(cells):
            # Favor remaining aims with no nearby foreground evidence.
            tree=cKDTree(np.column_stack((xy,p[:,2]))[::max(1,len(p)//12000)])
            for job in self.jobs:
                if tree.query(job['aim'])[0]<.15 and job is not self.goal:
                    job['priority']*=.65
        return dict(acquisition=kind,new_navigation_bins=len(self.observed)-count,
                    bin_width_m=.05,foreground_samples=len(p))

    def complete(self,estimate,t,inspection,scan):
        event=self.log[-1]
        if self.goal is None:
            self.looks.append(estimate[:2].copy())
            reason='Frontier observed, search updated map'
            safe=self.map.safe() & ~self.veto
            added=int(np.count_nonzero(safe & ~self.before_sweep))
            event.update(frontier_for=self.frontier_target,new_verified_cells=added)
            if added:
                self.stalled_frontiers.clear()
            else:
                self.stalled_frontiers.add(self.frontier_target)
        else:
            job=self.goal
            job['attempts'].append(estimate[:2].copy())
            if inspection['nearby_depth_returns']>0:
                self.jobs.remove(job)
                reason='Depth near aim, select next target'
            elif len(job['attempts'])>=2:
                self.jobs.remove(job)
                reason='Alternative missed, select next target'
            else:
                reason='No depth near aim, seek alternative bearing'
        event.update(outcome=reason,ended=round(t,4),map_after=self.map.stats())
        self.views.append(dict(time=round(t,4),mode=event['mode'],estimated=estimate.tolist(),
                               index=event['index'],outcome=reason,
                               added=scan.get('added') if scan else None))
        return reason
