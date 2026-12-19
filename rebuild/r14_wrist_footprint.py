"""Full-footprint ranking over native measured deficiency probes, not STL truth."""
from copy import deepcopy
import math

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from . import r08_plan as nav
from .r08_robot import STOW, REACH, DECK_Z
from .r08_mount import TOOL_T_OPTICAL
from .r08_drive import Hold
from .r08_optical import CFG
from .r09_plan import PatchMission
from .r09_robot_pass import FOCUS, HALF_FOV, FAR, NEAR, _look, _in_frame, obstacles_near, MAX_CAMERA_TURN, MIN_OVERLAP
from .r11_active_localization import projected_factor, transit
from .r13_mobile_recovery import DistinctMission, DistinctStripController
from .r14_wrist_support import add_xyz


class FootprintMission(DistinctMission):
    """Native 3 mm planning probe progress; all accepted points still saved."""
    def __init__(self,index):
        super().__init__(index)
        self.support=None
        self.pending_closed=0

    def set_support(self,support):
        p=np.asarray(support['probes']);n=np.asarray(support['normals']);d=np.asarray(support['distance_m']);ids=np.asarray(support['patch_index'])
        if (p.ndim!=2 or p.shape[1]!=3 or n.shape!=p.shape or d.shape!=(len(p),) or ids.shape!=(len(p),)
                or not np.isfinite(np.r_[p.ravel(),n.ravel(),d]).all() or np.any(d<0) or np.any(ids<0) or np.any(ids>=len(self.rows))):
            raise ValueError('Invalid measured footprint probe packet')
        self.support=support
        self.initial_deficit=int(np.count_nonzero(support['distance_m']>.003))

    def feedback(self,choice,record,points):
        if self.support is None:raise ValueError('R14 missing measured footprint support')
        old=len(self.wrist_cells)
        confirmed=PatchMission.feedback(self,choice,record,points)
        new=len(self.wrist_cells)-old
        d=self.support['distance_m'];before=int(np.count_nonzero(d>.003))
        accepted=bool(record['accepted'])
        if accepted:add_xyz(self.support['probes'],d,points)
        closed=before-int(np.count_nonzero(d>.003))
        self.pending_closed+=closed
        self.last_new_cells=closed
        # Four resolved native-support probes or cumulative equivalent is
        # material progress. Coarse fresh wrist cells alone don't reset it.
        self.last_novel=accepted and self.pending_closed>=4
        if self.last_novel:self.pending_closed=0
        if not accepted or not closed:
            self.failed.append((np.asarray(choice['xy']).copy(),np.asarray(choice['aim']).copy(),float(choice['yaw']),choice.get('localization_camera')))
        row=self.policy.outcome(capture='depth' in record or 'native_pixels' in record,accepted=accepted,
               novel=self.last_novel,weak=self.weak,recovery=bool(choice.get('localization_only')),reason=record['reason'])
        row.update(row=choice['row'],confirmed=confirmed,new_wrist_voxels=new,closed_3mm_support_probes=closed,
                   remaining_support_probes=int(np.count_nonzero(d>.003)),pending_closed_probes=self.pending_closed)
        return confirmed


class FootprintRank:
    def __init__(self,mission):
        self.mission=mission
        ix=mission.index
        valid=(np.linalg.norm(ix['normals'],axis=1)>.9)&(ix['views']>=2)
        ids=np.flatnonzero(valid)
        mask=np.arange(ix['witnesses'].shape[1])[None,:]<ix['witness_count'][ids,None]
        self.witness=ix['witnesses'][ids][mask].astype(float)
        self.normals=np.broadcast_to(ix['normals'][ids,None,:],ix['witnesses'][ids].shape)[mask].astype(float)
        self.normals/=np.linalg.norm(self.normals,axis=1,keepdims=True)
        self.tree=cKDTree(self.witness)

    def estimate(self,T,*,occlusion=False):
        """Count visible unresolved probes in measured geometry (not coverage)."""
        s=self.mission.support;p=s['probes'];n=s['normals']
        local=(p-T[:3,3])@T[:3,:3];z=local[:,2]
        incidence=np.abs(np.einsum('ij,ij->i',p-T[:3,3],n))/np.maximum(.001,np.linalg.norm(local,axis=1))
        valid=_in_frame(p,T)&(incidence>=.3)
        ids=np.flatnonzero(valid)
        if occlusion and len(ids):
            # Actual measured geometry only; coarse depth screen and generous
            # cell tolerance to avoid claiming visibility behind known hits.
            q=self.witness[self.tree.query_ball_point(T[:3,3],FAR*1.5)]
            q=(q-T[:3,3])@T[:3,:3]
            q=q[(q[:,2]>.02)&(abs(q[:,:2])<=1.1*q[:,2,None]*HALF_FOV).all(1)]
            if len(q):
                bins=np.floor(q[:,:2]/q[:,2:]*120).astype(np.int64)
                key=bins[:,0]*10000+bins[:,1]
                order=np.argsort(key);key=key[order];depth=q[order,2]
                unique,first=np.unique(key,return_index=True);nearest=np.minimum.reduceat(depth,first)
                b=np.floor(local[ids,:2]/local[ids,2:]*120).astype(np.int64);keys=b[:,0]*10000+b[:,1]
                k=np.searchsorted(unique,keys);safe=np.minimum(k,len(unique)-1)
                valid_depth=(k==len(unique))|(unique[safe]!=keys)|(local[ids,2]<=nearest[safe]+.05)
                ids=ids[valid_depth]
        unmet=ids[s['distance_m'][ids]>.003]
        # Native sample spacing/angle and physical sensitivity are separate
        # from absolute pose uncertainty. Prefer close, favorable incidence.
        sigma=np.interp(z[unmet],CFG['noise']['z_m'],CFG['noise']['point_sigma_mm'])
        weight=incidence[unmet]/(np.maximum(1.,z[unmet]/FOCUS)*(1+(sigma/3.)**2))
        count=len(unmet);fraction=count/max(1,len(ids))
        gain=float(weight.sum())
        return dict(visible=len(ids),missing=count,missing_fraction=fraction,weighted_gain=gain,
                    sampled_area_m2=count*9e-6,patches=len(np.unique(s['patch_index'][unmet])))

    @staticmethod
    def useful(metric):
        # Bound a density-only acquisition that has almost no measured gap
        # support. At least six unresolved native probes, or thirty even
        # when a wide useful frame necessarily includes many dense surfaces.
        return metric['missing']>=6 and (metric['missing_fraction']>=.15 or metric['missing']>=30)

    def target_ids(self):
        s=self.mission.support;ids=s['patch_index'][s['distance_m']>.003]
        return np.unique(ids)

    def _target(self,aim,base,facing,standoff,rotation):
        orient=_look(rotation,facing)
        if orient is None:return None
        T=np.eye(4);T[:3,:3]=orient;T[:3,3]=aim-facing*standoff
        deck=np.r_[base[:2],DECK_Z]
        if np.linalg.norm(T[:3,3]-deck)>REACH+np.linalg.norm(TOOL_T_OPTICAL[:3,3]):return None
        return T

    def global_view(self,robot,pose,q,active,raw):
        mission=self.mission;routes=nav.route(mission.safe(),pose)
        if routes is None:return None
        optics=robot.fk(q,pose,optical=True);candidates=[]
        for i in self.target_ids():
            aim=mission.index['xyz'][i].astype(float);n=mission.index['normals'][i].astype(float)
            if np.linalg.norm(n)<.9:continue
            n/=np.linalg.norm(n)
            cells=np.unique(nav._grid(aim[:2]+mission.ring),axis=0)
            cells=cells[((cells>=0)&(cells<np.array(nav.SHAPE))).all(1)]
            costs=routes[1][tuple(cells.T)];good=np.isfinite(costs)
            cells,costs=cells[good],costs[good]
            if not len(cells):continue
            xy=cells*nav.STEP-nav.HALF;origin=np.column_stack((xy,np.full(len(xy),DECK_Z)))
            facing=aim-origin;facing/=np.linalg.norm(facing,axis=1,keepdims=True)
            aligned=n[None,:]*np.where(facing@n>=0,1.,-1.)[:,None]
            for directions,standoff in ((aligned,FOCUS),(facing,FOCUS),(facing,1.7),(aligned,1.7),(facing,2.2)):
                eye=aim-directions*standoff;reach=np.linalg.norm(eye-origin,axis=1)
                merit=reach+.035*costs;merit[reach>REACH+np.linalg.norm(TOOL_T_OPTICAL[:3,3])]=np.inf
                chosen=[];tested=0
                for k in np.argsort(merit,kind='stable'):
                    if not np.isfinite(merit[k]):break
                    if any(np.linalg.norm(xy[k]-xy[h])<.8 for h in chosen):continue
                    yaw=math.atan2(aim[1]-xy[k,1],aim[0]-xy[k,0]);base=np.r_[xy[k],yaw]
                    T=self._target(aim,base,directions[k],standoff,optics[:3,:3])
                    if T is None:continue
                    preview=dict(xy=base[:2],aim=aim,yaw=yaw,localization_camera=T)
                    if mission.repeated(preview):continue
                    metric=self.estimate(T);tested+=1
                    if self.useful(metric):
                        chosen.append(k)
                        score=metric['weighted_gain']*(.5+.5*metric['missing_fraction'])/(1+costs[k]/8)
                        candidates.append((score,int(i),base,cells[k],float(costs[k]),T))
                    if len(chosen)==3 or tested>=8:break
        shortlist=[]
        for _,i,base,cell,cost,T in sorted(candidates,key=lambda v:-v[0])[:64]:
            metric=self.estimate(T,occlusion=True)
            if not self.useful(metric):continue
            # Existing measured-map normals (not the hypothetical probes)
            # supply independent registration observability prediction.
            ids=self.tree.query_ball_point(T[:3,3],FAR*1.5)
            factor=projected_factor(self.witness[ids],self.normals[ids],T,base)
            if factor is None:continue
            j=factor.jacobian[:,:3];eig=np.linalg.eigvalsh(j.T@j)
            if eig[0]<=max(1e-10,eig[-1]*1e-6):continue
            path=nav.extract(routes,cell);J=transit(raw,path,base[2]);info=active.summary(factor,J)
            sigma=info['final_point_std_mm']
            score=metric['weighted_gain']*(.5+.5*metric['missing_fraction'])/((1+cost/8)*(1+sigma/3))
            shortlist.append((score,i,base,path,cost,T,metric,info))
        high_gain=sorted(shortlist,key=lambda v:-v[0])[:12]
        strong_geometry=sorted(shortlist,key=lambda v:(v[7]['final_point_std_mm'],-v[0]))[:12]
        checks=list({id(v):v for v in [*high_gain,*strong_geometry]}.values())
        feasible=[]
        for score,i,base,path,cost,T,metric,info in checks:
            lm=obstacles_near(mission,base);goal=robot.ik(T,base,seed=STOW,optical=True)
            if goal is None:continue
            deploy=robot.trajectory(STOW,goal,base,lm)
            back=robot.trajectory(goal,STOW,base,lm) if deploy['status']=='OK' else None
            if back is None or back['status']!='OK':continue
            feasible.append((score,i,base,path,cost,T,metric,info))
        if feasible:
            # Prefer a candidate whose conditional viewpoint information is
            # already within the 3 mm planning allocation. Otherwise rank
            # measured deficits and uncertainty jointly, without claiming
            # an unobserved pose or dropping actual acceptance criteria.
            _,i,base,path,cost,T,metric,info=max(feasible,key=lambda v:(v[7]['final_point_std_mm']<=3.,v[0]))
            job=mission.choice(i,base[:2],base[2],path,cost,False)
            job.update(localization_camera=T.tolist(),localization_only=False,footprint=metric,
                       footprint_information=info,footprint_candidates=len(candidates),
                       measured_clear_candidates=len(feasible),best_feasible_point_sigma_mm=min(v[7]['final_point_std_mm'] for v in feasible))
            return job
        return None

    def local_view(self,robot,pose,q,previous_camera,skipped):
        mission=self.mission;optics=robot.fk(q,pose,optical=True)
        landmarks=obstacles_near(mission,pose);previous=_in_frame(landmarks,previous_camera)
        if previous.sum()<12:return None
        candidates=[]
        for i in self.target_ids():
            if int(mission.rows[i]) in skipped:continue
            aim=mission.index['xyz'][i].astype(float)
            if np.linalg.norm(aim-np.r_[pose[:2],DECK_Z])>REACH+FAR+np.linalg.norm(TOOL_T_OPTICAL[:3,3]):continue
            direction=optics[:3,2];toward=aim-optics[:3,3]
            if np.linalg.norm(toward)<.001:continue
            toward/=np.linalg.norm(toward)
            n=mission.index['normals'][i].astype(float)
            if np.linalg.norm(n)<.9:continue
            n/=np.linalg.norm(n);n*=1 if n@direction>=0 else -1
            for facing in (direction,toward,n):
                if facing@direction<math.cos(MAX_CAMERA_TURN):continue
                for dist in (FOCUS,1.7,2.2):
                    T=self._target(aim,pose,facing,dist,optics[:3,:3])
                    if T is None:continue
                    if Rotation.from_matrix(T[:3,:3]@optics[:3,:3].T).magnitude()>MAX_CAMERA_TURN:continue
                    preview=dict(xy=pose[:2],aim=aim,yaw=pose[2],localization_camera=T)
                    if mission.repeated(preview):continue
                    v=_in_frame(landmarks,T);common=np.count_nonzero(v&previous)
                    overlap=common/max(1,int(v.sum()),int(previous.sum()))
                    if common<12 or overlap<MIN_OVERLAP:continue
                    metric=self.estimate(T)
                    if self.useful(metric):candidates.append((metric['weighted_gain']*(.5+.5*metric['missing_fraction']),int(i),T,overlap))
        for _,i,T,overlap in sorted(candidates,key=lambda v:-v[0])[:24]:
            metric=self.estimate(T,occlusion=True)
            if not self.useful(metric):continue
            ids=self.tree.query_ball_point(T[:3,3],FAR*1.5)
            factor=projected_factor(self.witness[ids],self.normals[ids],T,pose)
            if factor is None:continue
            j=factor.jacobian[:,:3];eig=np.linalg.eigvalsh(j.T@j)
            if eig[0]<=max(1e-10,eig[-1]*1e-6):continue
            goal=robot.ik(T,pose,seed=q,optical=True)
            if goal is None or np.max(abs(goal-q))>1.:continue
            path=robot.trajectory(q,goal,pose,landmarks)
            back=robot.trajectory(goal,STOW,pose,landmarks) if path['status']=='OK' else None
            if back is None or back['status']!='OK':continue
            job=mission.choice(i,pose[:2],pose[2],[pose[:2]],0.,True)
            job.update(localization_camera=T.tolist(),localization_only=False,footprint=metric,
                       strip=dict(projected_overlap=overlap,projected_missing_probes=metric['missing']))
            return job,path,back
        return None


class FootprintController(DistinctStripController):
    """R14 isolated controller; caller must install exact measured support."""
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.mission=FootprintMission(self.mission.index);self.policy=self.mission.policy
        self.log['replans']=self.mission.log;self.log['recovery_policy']=self.policy.history

    def install_support(self,support):
        self.mission.set_support(support);self.footprint=FootprintRank(self.mission)
        self.log['wrist_footprint_initial']=dict(probes=len(support['probes']),unresolved=self.mission.initial_deficit)

    def choose_job(self,reason):
        self.localizing=False
        prior=deepcopy(self.registrar.raw);prior.pose=self.pose.copy()
        if self.policy.recovery_needed() and self.policy.recoveries<self.policy.max_recoveries:
            job=self.active.choose(self.mission,self.robot,prior,self.pose)
            if job is not None:
                self.policy.recoveries+=1;self.localizing=True
                self.log['replans'].append(dict(reason='measured localization recovery',result='planned',plan=job))
                return job
            self.policy.empty_searches+=1
            if self.policy.stop():return None
        job=self.footprint.global_view(self.robot,self.pose,self.q,self.active,prior)
        self.log['replans'].append(dict(reason='measured native deficiency footprint',result='planned' if job else 'no supported useful footprint',plan=job))
        return job

    def approach_paths(self,job):
        T=np.asarray(job['localization_camera'])
        goal=self.robot.ik(T,self.pose,seed=self.q,optical=True)
        if goal is not None:
            path=self.robot.trajectory(self.q,goal,self.pose,obstacles_near(self.mission,self.pose))
            if path['status']=='OK':yield path

    def run(self,ready):
        if self.mission.support is None:raise Hold('No verified measured native footprint support')
        self._ready=ready
        for strip_id in range(3*len(self.mission.rows)):
            stop=self._budget(ready)
            if stop:return stop
            if not np.any(self.mission.support['distance_m']>.003):return 'Native measured footprint probes resolved'
            job=self.choose_job('distinct measured footprint')
            if not job:return self.policy.stop() or 'No remaining reachable measured deficiency footprint'
            self.progress(f'Strip {strip_id}: measured row {job["row"]}, approach {job["travel_m"]:.2f} m')
            if not self.follow(job):
                self.mission.feedback(job,dict(accepted=False,reason='S300 veto, replan'),[]);continue
            path=back=None
            for candidate in self.approach_paths(job):
                exit_path=self.robot.trajectory(np.asarray(candidate['samples'][-1]['q']),STOW,self.pose,obstacles_near(self.mission,self.pose))
                if exit_path['status']=='OK':path,back=candidate,exit_path;break
            if path is None:
                self.mission.feedback(job,dict(accepted=False,reason='No measured-clear wrist trajectory and exit'),[]);continue
            strip=dict(id=strip_id,base=self.pose.tolist(),rows=[],local_transitions=[]);self.log['strips'].append(strip)
            seen=set();kind='outbound'
            while True:
                record=self._capture(job,path,back,kind,strip_id,ready)
                if record is None:self._stow(job['row']);return 'Insufficient time or reserve for view and stow'
                strip['rows'].append(job['row']);seen.add(job['row'])
                stop=self._budget(ready)
                if stop:self._stow(job['row']);return stop
                next_view=None
                if self.continue_strip(record):
                    next_view=self.footprint.local_view(self.robot,self.pose,self.q,np.asarray(record['estimated_world_T_camera']),seen)
                if next_view is None:self._stow(job['row']);break
                job,path,back=next_view;kind='strip';strip['local_transitions'].append(job['strip'])
                self.log['replans'].append(dict(reason='new measured deficiency footprint strip',result='planned',plan=job))
        return 'Planning budget reached'
