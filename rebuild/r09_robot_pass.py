"""Release 09 planning of stopped, overlapping MR130 exposures along a local surface."""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .r08_drive import Controller, Hold
from .r08_robot import STOW
from .r08_plan import Mission
from .r08_optical import CFG
from .r09_registration import TrajectoryRegistrar


FOCUS = float(CFG['focus_m'])
HALF_FOV = np.tan(np.deg2rad(np.asarray(CFG['fov_deg'])) / 2)
NEAR, FAR = CFG['range_m']
PATCH_RADIUS = 1.0
MIN_TARGET_SHIFT = .18
MIN_OVERLAP = .30
MAX_CAMERA_TURN = math.radians(22)
ARM_TIME_SCALE = 1.5


def slow_arm_path(path, factor=ARM_TIME_SCALE):
    """Keep the checked joint route, reduce velocity and inertial acceleration."""
    if path['status'] != 'OK' or not math.isfinite(factor) or factor < 1.:
        raise ValueError('Expected checked path and non-decreasing time scale')
    samples = [dict(t=float(s['t']*factor),q=list(s['q']),
                    qd=(np.asarray(s['qd'])/factor).tolist(),
                    qdd=(np.asarray(s['qdd'])/factor**2).tolist())
               for s in path['samples']]
    return dict(path,duration_s=float(path['duration_s']*factor),
                samples=samples,time_scale=float(factor))


def _in_frame(xyz, camera):
    p = (xyz - camera[:3, 3]) @ camera[:3, :3]
    z = p[:, 2]
    return ((z >= NEAR) & (z <= FAR) &
            (abs(p[:, :2]) <= .90 * np.maximum(z[:, None], 0) * HALF_FOV).all(1))


def _look(rotation, forward):
    """Keep roll near the previous optical orientation while changing viewing direction."""
    z = forward / np.linalg.norm(forward)
    x = rotation[:, 0] - z * (rotation[:, 0] @ z)
    if np.linalg.norm(x) < 1.e-6:
        return None
    x /= np.linalg.norm(x)
    return np.c_[x, np.cross(z, x), z]


def _fit_normal(points, aim, camera):
    local = points[np.linalg.norm(points - aim, axis=1) < .26]
    if len(local) < 12:
        return None
    eig, axes = np.linalg.eigh(np.cov(local.T))
    # Reject ambiguous line/edge/multiple-layer patches.
    if eig[1] < 4.e-5 or eig[0] > .20 * eig[1]:
        return None
    n = axes[:, 0]
    return n if n @ (aim-camera) >= 0 else -n


def nearby(mission, pose, previous_aim):
    xyz = mission.index['xyz']
    delta = xyz - previous_aim
    distance = np.linalg.norm(delta, axis=1)
    ids = np.flatnonzero((distance >= MIN_TARGET_SHIFT) & (distance <= PATCH_RADIUS) &
                         ~mission.done)
    priorities = mission.index['priority'][ids]
    order = np.argsort(-(priorities / (1 + distance[ids])), kind='stable')
    for i in ids[order]:
        row = int(mission.rows[i])
        yaw = math.atan2(xyz[i, 1]-pose[1], xyz[i, 0]-pose[0])
        prior = mission.retries.get(row, [])
        if len(prior) >= 3 or any(math.cos(yaw-old) >= .80 for old in prior):
            continue
        yield dict(row=row, aim=xyz[i].tolist(), xy=pose[:2].tolist(), yaw=yaw,
                   path=[pose[:2].tolist()], travel_m=0.,
                   views=int(mission.index['views'][i]), priority=float(mission.index['priority'][i]),
                   attempt=len(prior)+1)


def obstacles_near(mission, pose):
    center = np.r_[pose[:2], 1.1]
    ids = mission.obstacles.query_ball_point(center, 3.4)
    obstacles = mission.index['landmarks'][ids]
    if mission.seen:
        local = [p[np.linalg.norm(p-center, axis=1) <= 3.4] for p in mission.seen]
        obstacles = np.concatenate([obstacles, *local])
    return obstacles


def surface_normal(choice, landmarks, camera):
    n = np.asarray(choice.get('normal',[0.,0.,0.]),float)
    aim = np.asarray(choice['aim'])
    if np.linalg.norm(n) < .5:
        return _fit_normal(landmarks,aim,camera)
    n /= np.linalg.norm(n)
    return n if n @ (aim-camera) >= 0 else -n


def initial_paths(mission,robot,choice,pose,q):
    """Prioritize a measured-normal view when an IK solution and path exist."""
    landmarks = obstacles_near(mission,pose)
    aim = np.asarray(choice['aim'])
    for goal in robot.aim(aim,pose,seed=q,optical=True):
        camera = robot.fk(goal,pose,optical=True)
        normal = surface_normal(choice,landmarks,camera[:3,3])
        if normal is not None and normal @ camera[:3,2] >= .50:
            orient = _look(camera[:3,:3],normal)
            if orient is not None:
                for standoff in (FOCUS,1.5,1.7):
                    target = np.eye(4)
                    target[:3,:3] = orient
                    target[:3,3] = aim-normal*standoff
                    adjusted = robot.ik(target,pose,seed=goal,optical=True)
                    if adjusted is not None:
                        path = robot.trajectory(q,adjusted,pose,landmarks)
                        if path['status']=='OK':
                            yield path
        # Keep original reachable bearing if normal-aligned wrist pose fails.
        path = robot.trajectory(q,goal,pose,landmarks)
        if path['status']=='OK':
            yield path


def local_transition(mission, robot, pose, q, previous, previous_camera, skipped=()):
    """Search nearby actual measured rows and return checked local and exit paths.

    A common measured point projects into both optical frusta as an overlap proxy.
    This does not establish visibility, matchability or reconstructed coverage.
    """
    landmarks = obstacles_near(mission, pose)
    if len(landmarks) < 12:
        return None
    optics = robot.fk(q, pose, optical=True)
    previous_aim = np.asarray(previous['aim'])
    overlap_ref = _in_frame(landmarks, previous_camera)
    if np.count_nonzero(overlap_ref) < 12:
        return None
    skip = set(skipped)
    scores = []
    candidates = (mission.local_candidates(pose,previous) if hasattr(mission,'local_candidates')
                  else nearby(mission,pose,previous_aim))
    for rank,choice in enumerate(candidates):
        if choice['row'] in skip:
            continue
        aim = np.asarray(choice['aim'])
        last = optics[:3, 2]
        n = surface_normal(choice,landmarks,optics[:3,3])
        directions = [last]
        if n is not None and last @ n >= math.cos(MAX_CAMERA_TURN):
            directions.insert(0, n)
        # Follow a surface strip while retaining a usable overlap with the
        # preceding accepted exposure. Try near nominal focus first.
        for direction in directions:
            orient = _look(optics[:3, :3], direction)
            if orient is None:
                continue
            angle = Rotation.from_matrix(orient @ optics[:3,:3].T).magnitude()
            if angle > MAX_CAMERA_TURN:
                continue
            for alpha in (1., .75, .55):
                center = alpha*aim + (1-alpha)*previous_aim
                for standoff in (FOCUS, 1.5, 1.7):
                    target = np.eye(4)
                    target[:3,:3] = orient
                    target[:3,3] = center - direction * standoff
                    if not _in_frame(aim[None,:],target)[0]:
                        continue
                    visible = _in_frame(landmarks, target)
                    shared = np.count_nonzero(visible & overlap_ref)
                    overlap = shared / max(np.count_nonzero(visible), np.count_nonzero(overlap_ref))
                    if shared < 12 or overlap < MIN_OVERLAP:
                        continue
                    # Preserve some newly projected support when retaining overlap.
                    new = np.count_nonzero(visible & ~overlap_ref)
                    if new < 6:
                        continue
                    score = (choice['priority'] * (1-abs(.50-overlap)) /
                             (1+.015*rank) /
                             (1 + abs(standoff-FOCUS) + np.linalg.norm(target[:3,3]-optics[:3,3])))
                    scores.append((score, choice, target, overlap, shared, new, angle))
    # A bounded search controls CPU time. Candidate visibility is only an
    # estimate. Motion and every acquisition still require physical guards.
    for _, choice, target, overlap, shared, new, angle in sorted(scores, key=lambda x: -x[0])[:24]:
        goal = robot.ik(target, pose, seed=q, optical=True)
        if goal is None or np.max(abs(goal-q)) > 1.0:
            continue
        path = robot.trajectory(q, goal, pose, landmarks)
        if path['status'] != 'OK':
            continue
        back = robot.trajectory(goal, STOW, pose, landmarks)
        if back['status'] != 'OK':
            continue
        choice['strip'] = dict(previous_row=previous['row'], projected_overlap=float(overlap),
                               projected_common=int(shared), projected_new=int(new),
                               turn_deg=float(math.degrees(angle)),
                               nominal_standoff_m=float(np.linalg.norm(np.asarray(choice['aim'])-target[:3,3])))
        return choice, path, back
    return None


class StripController(Controller):
    """Drop-in R09 controller. R08 Instrument and physical guard remain unchanged."""
    def __init__(self, index, io, log, progress, limit, view_limit, *, mission_factory=None):
        self.registrar = None
        super().__init__(index, io, log, progress, limit, view_limit)
        self.registrar = TrajectoryRegistrar(self.pose)
        if mission_factory is not None and mission_factory is not Mission:
            self.mission = mission_factory(index)
            self.log['replans'] = self.mission.log
        self.log['strips'] = []
        self._deployed = False

    def accept(self,state):
        if self.registrar is not None and self.t < state['t']:
            self.registrar.update(state['delta'])
        super().accept(state)

    def exposure(self,t,optical,uncertainty):
        """R09 instrument supplies the sequential measured odometry registrar."""
        return self.io.exposure_sequence(t,optical,uncertainty,self.pose,self.registrar)

    def choose_job(self, reason):
        return self.mission.choose(self.pose,reason)

    def approach_paths(self, job):
        return initial_paths(self.mission,self.robot,job,self.pose,self.q)

    def continue_strip(self, record):
        return True

    def _stow(self, row):
        if not self._deployed:
            return
        back = self.robot.trajectory(self.q, STOW, self.pose, obstacles_near(self.mission, self.pose))
        if back['status'] != 'OK':
            raise Hold('No measured-clear return to stow: ' + back['reason'])
        back = slow_arm_path(back)
        self.log['arm_plans'].append(dict(t=self.t,row=row,motion='stow',path=back))
        self.accept(self.io.actuate(back))
        if not self.stationary:
            raise Hold('Stowed arm not settled')
        self._deployed = False

    def _budget(self, ready):
        if self.t >= self.limit-10:
            return 'Powered interval complete'
        if self.view_limit is not None and len(self.log['observations']) >= self.view_limit:
            return 'Bounded experiment finished'
        if not ready():
            return 'Reserve hold before approach'
        return ''

    def _capture(self, job, path, back, kind, strip_id, ready):
        # Include measured-clear return to stow before committing a new view.
        path, back = slow_arm_path(path), slow_arm_path(back)
        need = path['duration_s'] + back['duration_s'] + 2 + 1.5 + 2.
        if self.t + need > self.limit or not ready():
            return None
        self.log['arm_plans'].append(dict(t=self.t,row=job['row'],motion=kind,path=path))
        self.accept(self.io.actuate(path))
        self._deployed = True
        if not self.stationary:
            raise Hold('Arm not settled')
        optical = self.robot.fk(self.q, self.pose, optical=True)
        uncertainty = self.robot.uncertainty(self.q,*self.priors())
        covariance = self.registrar.raw.camera_covariance(self.pose,optical)
        t = self.t
        self.progress(f'Strip {strip_id}, measured row {job["row"]}, settled at {t:.2f} s')
        record, xyz = self.exposure(t,optical,uncertainty)
        self.accept(self.io.wait(1.5))
        confirmed = self.mission.feedback(job, record, xyz)
        self.log['observations'].append(dict(row=job['row'],t=t,verified_bins=confirmed,
            accepted=bool(record['accepted']),points=int(record['points']),reason=record.get('reason',''),
            estimated_world_T_camera=optical.tolist(),priors=list(uncertainty),
            camera_prior_covariance=covariance.tolist(),
            strip_id=strip_id,transition=kind))
        self.progress(f'Strip {strip_id}: {confirmed} confirmed bins; {record["points"]} registered rows')
        # Optional R09 registration and planner hooks. They receive measured
        # records and prior, never the physics-side state or offline assessment.
        return record

    def run(self, ready):
        reason = 'initial measured map'
        for strip_id in range(3*len(self.mission.rows)):
            stop = self._budget(ready)
            if stop:
                return stop
            job = self.choose_job(reason)
            if not job:
                return 'No remaining supported approach'
            hypothetical = np.array([*job['xy'],job['yaw']])
            if 'localization_camera' not in job and not self.robot.aim(job['aim'],hypothetical,seed=self.q,optical=True):
                reason = 'No feasible optical IK from proposed bearing'
                self.mission.feedback(job,dict(accepted=False,reason=reason),[])
                continue
            self.progress(f'Strip {strip_id}: measured row {job["row"]}, approach {job["travel_m"]:.2f} m')
            if not self.follow(job):
                reason = 'S300 veto, replan'
                self.mission.feedback(job,dict(accepted=False,reason=reason),[])
                continue
            path, back = None, None
            for candidate in self.approach_paths(job):
                return_path = self.robot.trajectory(np.array(candidate['samples'][-1]['q']),
                    STOW,self.pose,obstacles_near(self.mission,self.pose))
                if return_path['status'] == 'OK':
                    path, back = candidate, return_path
                    break
            if path is None:
                reason = 'No measured-clear wrist trajectory and exit'
                self.mission.feedback(job,dict(accepted=False,reason=reason),[])
                continue
            strip = dict(id=strip_id, base=self.pose.tolist(), rows=[], local_transitions=[])
            self.log['strips'].append(strip)
            seen = set()
            previous = None
            anchor = None
            rejected_in_row = 0
            kind = 'outbound'
            while True:
                record = self._capture(job,path,back,kind,strip_id,ready)
                if record is None:
                    self._stow(job['row'])
                    return 'Insufficient time or reserve for view and stow'
                strip['rows'].append(job['row'])
                seen.add(job['row'])
                if record['accepted']:
                    # The accepted registered camera is the overlap reference.
                    # The live arm/base commands remain based on sensor estimates.
                    anchor = np.asarray(record['estimated_world_T_camera'],float)
                    if anchor.shape != (4,4) or not np.isfinite(anchor).all():
                        raise Hold('Accepted MR130 observation lacks a valid estimated transform')
                    previous = job
                    rejected_in_row = 0
                    reason = 'Confirmed measured detail, inspect adjacent measured strip'
                else:
                    reason = 'No accepted registration, change viewpoint'
                    rejected_in_row += 1
                stop = self._budget(ready)
                if stop:
                    self._stow(job['row'])
                    return stop
                # Retain the last reliable footprint. If there has not been
                # an accepted exposure, seek another fixed-map viewpoint
                # from the nominal estimate. After two consecutive failures,
                # end the local strip and reconsider global approach choices.
                next_view = None
                if rejected_in_row < 2 and self.continue_strip(record):
                    ref_job = previous if anchor is not None else job
                    ref_camera = anchor if anchor is not None else self.robot.fk(self.q,self.pose,optical=True)
                    next_view = local_transition(self.mission,self.robot,self.pose,self.q,ref_job,ref_camera,seen)
                if next_view is None:
                    self._stow(job['row'])
                    break
                job, path, back = next_view
                job['strip']['reference'] = 'registered' if anchor is not None else 'estimated-fixed-map'
                job['strip']['recovery'] = bool(rejected_in_row)
                self.log['replans'].append(dict(reason='Adjacent measured strip',result='planned',plan=job))
                strip['local_transitions'].append(job['strip'])
                kind = 'strip'
        return 'Planning budget reached'
