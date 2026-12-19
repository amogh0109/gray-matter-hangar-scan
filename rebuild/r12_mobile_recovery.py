"""Bounded measured-only successor to R11 active wrist controller.

The R11 runner/receipts and all sensor registration and physical guards stay
unchanged. Wire this class into a fresh successor runner only.
"""
from copy import deepcopy
from dataclasses import dataclass, field
import math

import numpy as np

from .r09_plan import PatchMission
from .r08_drive import Hold, _grid, rotate, turn, SPEED, ACCEL, TURN
from .r09_robot_pass import slow_arm_path
from .r11_active_localization import ActiveStripController, observed_factor
from .r12_navigation_state import NavigationState


@dataclass
class RecoveryBudget:
    """Operational failure ceilings, independent of score and hardware specs."""
    max_rejects: int = 6
    max_no_capture: int = 8
    max_no_progress: int = 12
    max_recoveries: int = 4
    weak_productive_limit: int = 3
    rejects: int = 0
    no_capture: int = 0
    no_progress: int = 0
    recoveries: int = 0
    weak_productive: int = 0
    history: list = field(default_factory=list)

    def recovery_needed(self):
        return self.rejects>0 or self.no_progress>=3 or self.weak_productive>=self.weak_productive_limit

    def stop(self):
        if self.rejects>=self.max_rejects:
            return 'Registration failure budget exhausted'
        if self.no_capture>=self.max_no_capture:
            return 'No safe capture approach within failure budget'
        if self.no_progress>=self.max_no_progress:
            return 'No novel supported measurements within progress budget'
        if self.recovery_needed() and self.recoveries>=self.max_recoveries and self.rejects>0:
            return 'Measured relocalization attempt budget exhausted'
        return ''

    def outcome(self, *, capture, accepted, novel, weak, recovery=False, reason=''):
        if capture:
            self.no_capture=0
            self.rejects=0 if accepted else self.rejects+1
        else:
            self.no_capture+=1
        self.no_progress=0 if accepted and novel else self.no_progress+1
        if accepted and novel:
            self.weak_productive=self.weak_productive+1 if weak else 0
        # A genuinely useful measured observation ends a recovery epoch.
        # Merely choosing a normal job, or obtaining another rejection, never does.
        if accepted and novel:
            self.recoveries=0
            if recovery:
                self.weak_productive=0
        if accepted and not weak:
            self.weak_productive=0
        row=dict(capture=bool(capture),accepted=bool(accepted),novel=bool(novel),weak=bool(weak),
                 recovery=bool(recovery),reason=reason,rejects=self.rejects,no_capture=self.no_capture,
                 no_progress=self.no_progress,recoveries=self.recoveries,weak_productive=self.weak_productive,
                 stop=self.stop())
        self.history.append(row)
        return row


class RecoveryMission(PatchMission):
    """Suppress materially repeated failed views without changing free-space evidence."""
    def __init__(self,index):
        super().__init__(index)
        self.policy=RecoveryBudget()
        self.failed=[]
        self.excluded=set()
        self.weak=False
        self.last_novel=False

    def eligible(self,i):
        return int(self.rows[i]) not in self.excluded and super().eligible(i)

    def repeated(self,job):
        xy,aim=np.asarray(job['xy']),np.asarray(job['aim'])
        yaw=float(job['yaw'])
        # Near-identical basing, target and bearing are an unsuccessful view
        # revisit even when a different dense fixed-map row ID was selected.
        return any(np.linalg.norm(xy-b)<.4 and np.linalg.norm(aim-a)<.4 and
                   math.cos(yaw-h)>math.cos(math.radians(20.)) for b,a,h in self.failed)

    def choose(self,estimate,reason='initial'):
        # Exclude a duplicate row only for this shortlist search, retaining
        # the possibility of a genuinely different future bearing.
        try:
            for _ in range(8):
                job=super().choose(estimate,reason)
                if job is None or not self.repeated(job):
                    return job
                self.excluded.add(job['row'])
                self.log.append(dict(reason='suppressed near-identical unsuccessful view',result='skipped',row=job['row']))
            return None
        finally:
            self.excluded.clear()

    def local_candidates(self,pose,previous_choice=None):
        for job in super().local_candidates(pose,previous_choice):
            if not self.repeated(job):
                yield job

    def feedback(self,choice,record,points):
        before=len(self.wrist_cells)
        confirmed=super().feedback(choice,record,points)
        novel=bool(confirmed or len(self.wrist_cells)>before)
        accepted=bool(record['accepted'])
        capture='depth' in record or 'native_pixels' in record
        self.last_novel=accepted and novel
        if not self.last_novel:
            self.failed.append((np.asarray(choice['xy']).copy(),np.asarray(choice['aim']).copy(),float(choice['yaw'])))
        row=self.policy.outcome(capture=capture,accepted=accepted,novel=novel,weak=self.weak,
                                recovery=bool(choice.get('localization_only')),reason=record['reason'])
        row.update(row=choice['row'],confirmed=confirmed,new_wrist_voxels=len(self.wrist_cells)-before)
        return confirmed


class RecoveryStripController(ActiveStripController):
    """Separate calibrated navigation estimate and original odometry registration prior.

    Only already accepted MR130 anchors can update the planning pose. Raw
    odometry stays separate and the original NIS, absolute-correction, held-out
    and all other sensor gates receive exactly that same raw frame lineage.
    """
    def __init__(self,*args,**kwargs):
        kwargs['mission_factory']=RecoveryMission
        super().__init__(*args,**kwargs)
        self.registrar=NavigationState(self.registrar.raw.pose)
        self.policy=self.mission.policy
        self.log['recovery_policy']=self.policy.history
        self.log['recovery_limits']=dict(max_rejects=self.policy.max_rejects,max_no_capture=self.policy.max_no_capture,
                                        max_no_progress=self.policy.max_no_progress,max_recoveries=self.policy.max_recoveries,
                                        weak_productive_limit=self.policy.weak_productive_limit)

    def accept(self,state):
        super().accept(state)
        if self.registrar is not None:
            # The parent integrates both measured odometry chains; use the
            # validated corrected chain for actual planner/navigation inputs.
            self.pose=self.registrar.corrected.pose.copy()
            self.log['estimates'][-1].update(pose=self.pose.tolist(),raw_pose=self.registrar.raw.pose.tolist(),
                base_covariance=self.registrar.corrected.base_covariance().tolist(),anchor_count=self.registrar.anchor_count)

    def priors(self):
        xy,yaw=super().priors()
        if isinstance(self.registrar,NavigationState):
            C=self.registrar.corrected.base_covariance()
            # Preserve original braking margin inflation and include any
            # larger full covariance from the new accepted-anchor chain.
            xy=max(xy,float(np.sqrt(np.linalg.eigvalsh(C[:2,:2])[-1])))
            yaw=max(yaw,float(np.sqrt(C[2,2])))
        return xy,yaw

    def exposure(self,t,optical,uncertainty):
        raw=self.registrar.raw.pose.copy()
        before=self.registrar.corrected.pose.copy()
        before_cov=self.registrar.corrected.base_covariance()
        before_count=self.registrar.anchor_count
        before_t=self.registrar.last_capture_t
        before_previous=self.registrar.previous
        before_keyframes=tuple(map(id,self.registrar.keyframes))
        raw_optical=self.robot.fk(self.q,raw,optical=True)
        self._raw_capture_covariance=self.registrar.raw.camera_covariance(raw,raw_optical)
        self._raw_capture_camera=raw_optical.copy()
        self.registrar.capture_mode='relocalize' if self.policy.rejects else 'track'
        record,xyz=self.io.exposure_sequence(t,raw_optical,uncertainty,raw,self.registrar)
        camera=np.asarray(record['estimated_world_T_camera']) if record['accepted'] else optical
        if not np.allclose(raw,self.registrar.raw.pose,atol=1e-9,rtol=0):
            raise Hold('Unexpected raw odometry frame change in wrist capture')
        if (not np.allclose(before,self.registrar.corrected.pose,atol=1e-9,rtol=0) or
                not np.allclose(before_cov,self.registrar.corrected.base_covariance(),atol=1e-12,rtol=0) or
                self.registrar.anchor_count!=before_count or self.registrar.last_capture_t!=before_t or
                self.registrar.previous is not before_previous or tuple(map(id,self.registrar.keyframes))!=before_keyframes):
            raise Hold('Sensor attempted to apply an anchor before robot consumption')
        if record.get('registration_mode')!=self.registrar.capture_mode:
            raise Hold('Wrist registration mode differs from preselected capture mode')
        try:
            self.registrar.consume(t,record,raw_optical,xyz)
        except (ValueError,np.linalg.LinAlgError) as exc:
            raise Hold('Unqualified wrist map anchor: '+str(exc)) from exc
        self.pose=self.registrar.corrected.pose.copy()
        factor=observed_factor(xyz,self.io.device.reference,camera,self.pose) if record['accepted'] else None
        summary=self.active.observe(self.registrar.raw,camera,factor)
        self.weak=summary is None or summary['final_point_std_mm']>3.
        self.mission.weak=self.weak
        self.log['active_localization'].append(dict(t=t,localization_view=self.localizing,
                  registration_accepted=bool(record['accepted']),independent_factor=factor is not None,
                  conditional=summary,weak=self.weak,raw_pose=raw.tolist(),navigation_pose=self.pose.tolist(),
                  navigation_covariance=self.registrar.corrected.base_covariance().tolist(),
                  anchor_count=self.registrar.anchor_count,registration_mode=self.registrar.capture_mode,
                  used_for='route ranking only; accepted registration anchors navigation'))
        return record,xyz

    def _capture(self,job,path,back,kind,strip_id,ready):
        # Retain the existing time-scaled deployed and return trajectories.
        # Recheck stop/reserve after deployment as well as before motion, so
        # a stop requested while deploying never starts a fresh exposure.
        path,back=slow_arm_path(path),slow_arm_path(back)
        need=path['duration_s']+back['duration_s']+2+1.5+2.
        if self.t+need>self.limit or not ready():
            return None
        self.log['arm_plans'].append(dict(t=self.t,row=job['row'],motion=kind,path=path))
        self.accept(self.io.actuate(path))
        self._deployed=True
        if not self.stationary:
            raise Hold('Arm not settled')
        if not ready():
            return None  # inherited loop checks and performs guarded stow
        optical=self.robot.fk(self.q,self.pose,optical=True)
        uncertainty=self.robot.uncertainty(self.q,*self.priors())
        t=self.t
        self.progress(f'Strip {strip_id}, measured row {job["row"]}, settled at {t:.2f} s')
        record,xyz=self.exposure(t,optical,uncertainty)
        self.accept(self.io.wait(1.5))
        confirmed=self.mission.feedback(job,record,xyz)
        self.log['observations'].append(dict(row=job['row'],t=t,verified_bins=confirmed,
            accepted=bool(record['accepted']),points=int(record['points']),reason=record.get('reason',''),
            estimated_world_T_camera=optical.tolist(),priors=list(uncertainty),
            raw_camera_prior=self._raw_capture_camera.tolist(),camera_prior_covariance=self._raw_capture_covariance.tolist(),
            planning_camera_is_corrected_estimate=True,strip_id=strip_id,transition=kind))
        self.progress(f'Strip {strip_id}: {confirmed} confirmed bins; {record["points"]} registered rows')
        return record

    def follow(self,job):
        """R08 measured guard and follower, with cooperative stop each tick."""
        path=np.asarray(job['path']); i=0
        while self.t<self.limit-5:
            if not self._ready():
                self.brake()
                raise Hold('Operator, wall-time or reserve hold during guarded base approach')
            points=self.io.sweep()
            if not len(points) and not self.mission.safe()[tuple(_grid(self.pose[:2]))]:
                self.brake()
                raise Hold('Unsupported footprint')
            while i+1<len(path) and np.linalg.norm(path[i]-self.pose[:2])<.14:
                i+=1
            delta=path[i]-self.pose[:2]
            distance=float(np.linalg.norm(delta))
            angle=turn(job['yaw']-self.pose[2])
            if i==len(path)-1 and distance<.038 and abs(angle)<.018:
                self.brake()
                return True
            if self.mission.observe(self.pose,points):
                ids=_grid(path[i:])
                if not self.mission.safe()[tuple(ids.T)].all():
                    self.brake()
                    return False
            if distance>.02:
                direction=delta/max(distance,1e-9)
                local=direction@rotate(self.pose[2])
                ahead=points[:,:2]@local
                lateral=points[:,:2]@np.array([-local[1],local[0]])
                margin=1.1+2*self.priors()[0]
                if np.any((ahead>0)&(ahead<margin)&(abs(lateral)<.75)):
                    self.brake()
                    return False
            k=min(i+1,len(path)-1)
            vec=path[k]-self.pose[:2]; norm=np.linalg.norm(vec)
            speed=min(.90*SPEED,math.sqrt(1.1*ACCEL*norm),1.2*norm)
            v=vec*(speed/max(norm,1e-8))
            omega=float(np.clip(1.1*angle,-.85*TURN,.85*TURN))
            self.accept(self.io.tick([*v,omega],self.pose[2]))
        self.brake()
        raise Hold('Drive budget reached')

    def choose_job(self,reason):
        self.localizing=False
        if self.policy.recovery_needed() and self.policy.recoveries<self.policy.max_recoveries:
            # Preserve the common raw uncertainty Jacobian while predicting
            # travel from the valid corrected navigation estimate.
            active_prior=deepcopy(self.registrar.raw)
            active_prior.pose=self.pose.copy()
            self.policy.recoveries+=1
            for _ in range(2):
                job=self.active.choose(self.mission,self.robot,active_prior,self.pose)
                if job is None:
                    break
                if self.mission.repeated(job) or job['row'] in self.mission.excluded:
                    self.log['replans'].append(dict(reason='suppressed failed localization viewpoint',result='skipped',row=job['row']))
                    continue
                self.localizing=True
                self.log['replans'].append(dict(reason='bounded measured localization recovery',result='planned',plan=job))
                return job
            self.log['replans'].append(dict(reason='no distinct reachable informative recovery view',result='hold recovery search'))
            if self.policy.stop():
                return None
        return self.mission.choose(self.pose,reason)

    def _budget(self,ready):
        # Parent always calls this between approaches and immediately after a
        # capture; on either exit the arm is stowed by the unchanged run loop.
        return self.policy.stop() or super()._budget(ready)

    def continue_strip(self,record):
        # A conditional information diagnostic is not a registration gate.
        # Allow productive measured overlaps locally (existing IK/clearance
        # and full registration gates), rather than drive away after every
        # weak-but-accepted frame. Periodically seek actual distinct anchors.
        return (not self.localizing and record['accepted'] and self.mission.last_novel
                and not self.policy.recovery_needed())

    def run(self,ready):
        self._ready=ready
        result=super().run(ready)
        return self.policy.stop() or result
