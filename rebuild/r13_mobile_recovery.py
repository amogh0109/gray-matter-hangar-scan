"""Successor measured recovery selection, distinct from the sealed R12 source."""
from copy import deepcopy
from dataclasses import dataclass
import math

import numpy as np

from . import r08_plan as nav
from .r08_robot import STOW, REACH, DECK_Z
from .r08_mount import TOOL_T_OPTICAL
from .r09_robot_pass import FOCUS, _look, obstacles_near
from .r11_active_localization import ActiveLocalization, projected_factor, transit
from .r11_pose_rank import Factor
from .r12_mobile_recovery import RecoveryBudget, RecoveryMission, RecoveryStripController


@dataclass
class DistinctBudget(RecoveryBudget):
    max_empty_searches: int = 2
    empty_searches: int = 0

    def stop(self):
        reason=super().stop()
        if reason:
            return reason
        if self.recovery_needed() and self.rejects and self.empty_searches>=self.max_empty_searches:
            return 'No distinct informative recovery in bounded searches'
        return ''

    def outcome(self,**kwargs):
        if kwargs['accepted']:
            # New accepted map anchor can change reachable viewpoints, even
            # when surface novelty is low. Other budgets still apply.
            self.empty_searches=0
        row=super().outcome(**kwargs)
        row['empty_searches']=self.empty_searches
        return row


class DistinctMission(RecoveryMission):
    """Measure cumulative useful novelty separately from registered point count."""
    min_new_cells=25

    def __init__(self,index):
        super().__init__(index)
        self.policy=DistinctBudget()
        self.pending_cells=0
        self.last_new_cells=0

    def repeated(self,job):
        xy=np.asarray(job['xy']); aim=np.asarray(job['aim']); yaw=float(job['yaw'])
        camera=job.get('localization_camera')
        for b,a,h,old_camera in self.failed:
            if (np.linalg.norm(xy-b)>=.4 or np.linalg.norm(aim-a)>=.4 or
                    math.cos(yaw-h)<=math.cos(math.radians(20.))):
                continue
            if camera is not None and old_camera is not None:
                T=np.asarray(camera); old=np.asarray(old_camera)
                if (np.linalg.norm(T[:3,3]-old[:3,3])>=.15 or
                        T[:3,2]@old[:3,2]<=math.cos(math.radians(20.))):
                    continue
            return True
        return False

    def feedback(self,choice,record,points):
        # Retain the original measured point matching and patch completion.
        # An accepted observation is always an anchor; small incidental new
        # voxels accumulate until material novelty, rather than reset budget.
        from .r09_plan import PatchMission
        before=len(self.wrist_cells)
        confirmed=PatchMission.feedback(self,choice,record,points)
        new=len(self.wrist_cells)-before
        self.last_new_cells=new
        accepted=bool(record['accepted'])
        self.pending_cells+=new
        novel=accepted and bool(confirmed or self.pending_cells>=self.min_new_cells)
        self.last_novel=novel
        if novel:
            self.pending_cells=0
        if not accepted or (not confirmed and new==0):
            self.failed.append((np.asarray(choice['xy']).copy(),np.asarray(choice['aim']).copy(),
                                float(choice['yaw']),choice.get('localization_camera')))
        row=self.policy.outcome(capture='depth' in record or 'native_pixels' in record,accepted=accepted,
                                novel=novel,weak=self.weak,recovery=bool(choice.get('localization_only')),reason=record['reason'])
        row.update(row=choice['row'],confirmed=confirmed,new_wrist_voxels=new,pending_new_wrist_voxels=self.pending_cells)
        return confirmed


def _dominant(factor,camera):
    # Optical translation columns are measured local normals; rotate into
    # estimated map frame for a sign-independent normal scatter diagnostic.
    normals=factor.jacobian[:,3:6]@camera[:3,:3].T
    return np.linalg.eigh(normals.T@normals)[1][:,-1]


class DistinctLocalization(ActiveLocalization):
    """Rank only distinct measured geometry, with a normal-diverse shortlist."""
    def __init__(self,raw):
        super().__init__(raw)
        self.last_observed_normal=None
        self.recovery_reference=None
        self.recovery_keyframes=()
        self.search_log=[]

    def observe(self,raw,camera,factor):
        if factor is not None:
            self.last_observed_normal=_dominant(factor,camera)
        return super().observe(raw,camera,factor)

    def choose(self,mission,robot,raw,pose):
        routes=nav.route(mission.safe(),pose)
        search=dict(projected=0,duplicate=0,nonimproving=0,ik_failed=0,clearance_failed=0,checked=0)
        self.search_log.append(search)
        if routes is None or self.last_camera is None:
            search['reason']='No supported base or camera estimate'
            return None
        index=mission.index;xyz,normals=index['xyz'],index['normals']
        d=np.linalg.norm(xyz[:,:2]-pose[:2],axis=1)
        ids=np.flatnonzero((d<=16.)&(xyz[:,2]<4.)&(np.linalg.norm(normals,axis=1)>.9)&(index['views']>=2))
        if not len(ids):
            search['reason']='No measured independent support'
            return None
        valid=np.arange(index['witnesses'].shape[1])[None,:]<index['witness_count'][ids,None]
        points=index['witnesses'][ids][valid].astype(float)
        n=np.broadcast_to(normals[ids,None,:],index['witnesses'][ids].shape)[valid].astype(float)
        n/=np.linalg.norm(n,axis=1,keepdims=True)
        ref_normal=self.last_observed_normal if self.last_observed_normal is not None else self.last_camera[:3,2]
        diversity=1-abs(normals[ids]@ref_normal)
        primary=ids[np.argsort(-(diversity+.12)/(1+d[ids]/4),kind='stable')[:200]]
        sides=ids[np.argsort(abs(normals[ids,2])+.018*d[ids],kind='stable')[:80]]
        candidates=[]
        empty=Factor(np.empty((0,3),int),np.empty((0,10)),np.empty(0))
        for i in np.unique(np.r_[primary,sides]):
            aim=xyz[i].astype(float);row=int(index['rows'][i])
            cells=np.unique(nav._grid(aim[:2]+mission.ring),axis=0)
            cells=cells[((cells>=0)&(cells<np.array(nav.SHAPE))).all(1)]
            cost=routes[1][tuple(cells.T)]
            keep=np.isfinite(cost)&(cost>=1.)&(cost<=14.)
            cells,cost=cells[keep],cost[keep]
            if not len(cells):continue
            xy=cells*nav.STEP-nav.HALF
            origin=np.column_stack((xy,np.full(len(xy),DECK_Z)))
            direction=aim-origin;direction/=np.linalg.norm(direction,axis=1,keepdims=True)
            normal=normals[i]/np.linalg.norm(normals[i]); aligned=normal[None,:]*np.where(direction@normal>=0,1.,-1.)[:,None]
            for facing,standoff in ((aligned,FOCUS),(direction,FOCUS),(direction,1.7),(aligned,1.7)):
                eye=aim-facing*standoff;reach=np.linalg.norm(eye-origin,axis=1)
                merit=reach+.12*cost
                merit[(reach>REACH+np.linalg.norm(TOOL_T_OPTICAL[:3,3]))|(np.linalg.norm(xy-pose[:2],axis=1)<1.)]=np.inf
                chosen=[]
                tested=0
                for k in np.argsort(merit,kind='stable'):
                    if not np.isfinite(merit[k]):break
                    if any(np.linalg.norm(xy[k]-xy[h])<.8 for h in chosen):continue
                    # Pre-filter duplicates before they can consume the two
                    # spatial alternatives for this measured target.
                    yaw=math.atan2(aim[1]-xy[k,1],aim[0]-xy[k,0]);base=np.r_[xy[k],yaw]
                    orient=_look(self.last_camera[:3,:3],facing[k])
                    if orient is None:continue
                    T=np.eye(4);T[:3,:3],T[:3,3]=orient,eye[k]
                    preview=dict(row=row,xy=base[:2],yaw=yaw,aim=aim,localization_camera=T)
                    if mission.repeated(preview):
                        search['duplicate']+=1;continue
                    if (row,*cells[k]) in self.attempted:
                        search['duplicate']+=1;continue
                    fac=projected_factor(points,n,T,base)
                    tested+=1
                    if fac is not None:
                        chosen.append(k)
                        path=nav.extract(routes,cells[k]);J=transit(raw,path,yaw)
                        info=self.summary(fac,J); sigma=info['final_point_std_mm']
                        angle=float(np.rad2deg(np.arccos(np.clip(abs(_dominant(fac,T)@ref_normal),0,1))))
                        candidates.append((sigma+.025*cost[k],angle,i,base,path,float(cost[k]),T,info,tuple(cells[k]),J))
                    if len(chosen)==2 or tested==8:break
        search['projected']=len(candidates)
        # Original 48 expensive IK/trajectory checks, allocated to both
        # conditional covariance quality and distinct normal orientation.
        quality=sorted(candidates,key=lambda v:v[0])[:24]
        geometric=sorted(candidates,key=lambda v:(-v[1],v[0]))[:24]
        shortlist=list({id(v):v for v in [*quality,*geometric]}.values())
        # Prefer diversity among comparably informative candidates, without
        # taking uninformative scans solely to achieve angular separation.
        feasible=[]
        for merit,angle,i,base,path,cost,T,info,cell,J in shortlist:
            if self.factors:
                baseline=self.summary(empty,J)['final_point_std_mm'];gain=baseline-info['final_point_std_mm']
                if gain<=0:
                    search['nonimproving']+=1;continue
                info.update(without_capture_std_mm=baseline,conditional_gain_mm=gain)
            search['checked']+=1
            lm=obstacles_near(mission,base);q=robot.ik(T,base,seed=STOW,optical=True)
            if q is None:
                search['ik_failed']+=1;continue
            deploy=robot.trajectory(STOW,q,base,lm)
            back=robot.trajectory(q,STOW,base,lm) if deploy['status']=='OK' else None
            if back is None or back['status']!='OK':
                search['clearance_failed']+=1;continue
            feasible.append((merit,angle,i,base,path,cost,T,info,cell))
        search['feasible']=len(feasible)
        if not feasible:
            search['reason']='No distinct informative measured-clear candidate'
            return None
        best=min(v[0] for v in feasible)
        # Within 10% of best uncertainty/travel merit, favor additional
        # measured normal diversity; larger sacrifices need new evidence.
        selected=max((v for v in feasible if v[0]<=1.10*best),key=lambda v:(v[1],-v[0]))
        if self.recovery_reference is not None and self.recovery_keyframes:
            from .r13_recovery_support import rank
            # Depth-vetted keyframe support is preferred over an unverified
            # frustum-only overlap, but predicted support never accepts a scan.
            # Bound the expensive native-map queries to representative feasible views.
            ordered=sorted(feasible,key=lambda v:v[0])[:12]
            diverse=sorted(feasible,key=lambda v:-v[1])[:4]
            shortlist=list({id(v):v for v in [*ordered,*diverse]}.values())
            supported=[]
            for v in shortlist:
                overlap=rank(v[6],self.recovery_keyframes,v[3][:2],self.recovery_reference)
                if overlap['eligible']:
                    supported.append((v,overlap))
            search.update(keyframe_depth_checked=len(shortlist),keyframe_depth_supported=len(supported))
            if supported:
                cbest=min(v[0] for v,_ in supported)
                selected,overlap=max(((v,o) for v,o in supported if v[0]<=1.10*cbest),
                                     key=lambda item:(item[1]['best']['witnesses'],item[0][1],-item[0][0]))
                search['selected_keyframe_support']=overlap
                selected[7]['predicted_prior_keyframe_support']=overlap
            else:
                search['keyframe_depth_status']='No independently supported predicted overlap; fixed-map diagnostic only'
        _,angle,i,base,path,cost,T,info,cell=selected
        job=mission.choice(i,base[:2],base[2],path,cost,False)
        self.attempted.add((job['row'],*cell))
        job.update(localization_camera=T.tolist(),localization_prediction=info,localization_only=True,
                   localization_screened=len(candidates),predicted_normal_separation_deg=angle)
        search.update(selected_row=job['row'],selected_angle_deg=angle)
        return job


class DistinctStripController(RecoveryStripController):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.mission=DistinctMission(self.mission.index)
        self.policy=self.mission.policy
        self.active=DistinctLocalization(self.registrar.raw)
        self.log['replans']=self.mission.log
        self.log['recovery_policy']=self.policy.history
        self.log['recovery_searches']=self.active.search_log
        self.log['recovery_limits'].update(max_empty_searches=self.policy.max_empty_searches,
                                         min_new_wrist_voxels=self.mission.min_new_cells)

    def choose_job(self,reason):
        self.localizing=False
        if self.policy.recovery_needed() and self.policy.recoveries<self.policy.max_recoveries:
            prior=deepcopy(self.registrar.raw);prior.pose=self.pose.copy()
            job=self.active.choose(self.mission,self.robot,prior,self.pose)
            if job is not None:
                self.policy.recoveries+=1
                self.localizing=True
                self.log['replans'].append(dict(reason='distinct measured localization recovery',result='planned',plan=job))
                return job
            self.policy.empty_searches+=1
            self.log['replans'].append(dict(reason='no distinct informative recovery candidate',result='search exhausted',
                                            dispatched_recoveries=self.policy.recoveries,empty_searches=self.policy.empty_searches))
            if self.policy.stop():return None
        return self.mission.choose(self.pose,reason)

    def continue_strip(self,record):
        # A few sparse, genuinely new cells can accumulate across at most
        # two successive local views, without resetting the progress budget.
        return (not self.localizing and record['accepted'] and
                (self.mission.last_novel or self.mission.last_new_cells>0) and
                not self.policy.recovery_needed())
