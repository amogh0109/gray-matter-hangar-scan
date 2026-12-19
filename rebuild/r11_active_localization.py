"""Measured-map active localization for the R11 coordinated wrist mission.

Conditional information is a route-selection diagnostic. Original independent
registration, motion, and cloud retention gates still decide each exposure.
"""
from copy import deepcopy
import math

import numpy as np
from scipy.spatial import cKDTree

from . import r08_plan as nav
from .r08_optical import STRESS
from .r08_robot import STOW, REACH, DECK_Z
from .r08_mount import TOOL_T_OPTICAL
from .r09_registration import rotation2
from .r09_robot_pass import StripController, FOCUS, _in_frame, _look, obstacles_near
from .r11_pose_rank import Factor, point_plane_factors, moving_summary


LEVER_M = 3.
WINDOW = 8


def transit(prior, path, yaw):
    """Copy the live odometry sensitivity and predict a graph transit."""
    estimate = deepcopy(prior)
    angle = math.atan2(math.sin(yaw-estimate.pose[2]), math.cos(yaw-estimate.pose[2]))
    estimate.update([0., 0., angle])
    for xy in path:
        delta = rotation2(estimate.pose[2]).T @ (xy-estimate.pose[:2])
        estimate.update([*delta, 0.])
    return estimate.jacobian.copy()


def observed_factor(points, reference, camera, base):
    """Build a factor from accepted native XYZ and fixed measured correspondences."""
    p = points[np.linspace(0,len(points)-1,min(16000,len(points)),dtype=int)]
    local = (p-camera[:3,3]) @ camera[:3,:3]
    held = (np.floor(local/.05).astype(np.int64) @ [19,31,7]) % 5 == 0
    dest = reference.patch(p,.08)
    if len(dest)<100:
        return None
    tree = cKDTree(dest)
    neighbors = dest[tree.query(dest,k=12)[1]]
    delta = neighbors-neighbors.mean(axis=1,keepdims=True)
    eig, axes = np.linalg.eigh(delta.transpose(0,2,1)@delta/12)
    valid = (eig[:,1]>1e-9)&(eig[:,0]<.22*eig[:,1])&(eig[:,2]<.0064)
    dest, normals = dest[valid], axes[valid,:,0]
    if len(dest)<100:
        return None
    distance, k = cKDTree(dest).query(p,distance_upper_bound=.035)
    train = np.isfinite(distance)&~held
    test = np.isfinite(distance)&held
    if train.sum()<120 or test.sum()<48:
        return None
    # Independent withheld cell check in addition to the original registration
    # gate. Never turn a rejected camera into an accepted information anchor.
    residuals = np.einsum('ij,ij->i',p[test]-dest[k[test]],normals[k[test]])
    if np.median(abs(residuals))>.006 or np.percentile(abs(residuals),90)>.020:
        return None
    residual = np.einsum('ij,ij->i',p[train]-dest[k[train]],normals[k[train]])
    scale = float(np.clip(np.median(abs(residual))*1.48,.002,.02))
    return point_plane_factors(p[train],normals[k[train]],camera,base[:2],scale,residual=residual)


def projected_factor(points,normals,camera,base):
    local = (points-camera[:3,3])@camera[:3,:3]
    incidence = abs(np.einsum('ij,ij->i',points-camera[:3,3],normals))/np.maximum(.001,np.linalg.norm(local,axis=1))
    ids = np.flatnonzero(_in_frame(points,camera)&(incidence>=.3))
    if len(ids)<30:
        return None
    # Conservative coarse depth screen on known measured geometry only.
    bins = np.floor(local[ids,:2]/local[ids,2:]*160).astype(int)
    _, inv = np.unique(bins,axis=0,return_inverse=True)
    near = np.full(inv.max()+1,np.inf)
    np.minimum.at(near,inv,local[ids,2])
    ids = ids[local[ids,2]<=near[inv]+.05]
    if len(ids)<30:
        return None
    factor = point_plane_factors(points[ids],normals[ids],camera,base[:2],.003)
    if len(factor.cells)<20:
        return None
    return factor


class ActiveLocalization:
    def __init__(self, raw):
        self.prior = np.diag(raw.sigmas[:3]**2)
        self.wheels = raw.sigmas[3:].copy()
        self.optical = [math.hypot(.0001,STRESS['mount_translation_sigma_m'])]*3
        self.optical += [math.hypot(.0002,STRESS['mount_rotation_sigma_rad'])]*3+[STRESS['scale_sigma']]
        self.factors = []
        self.jacobians = []
        self.last_camera = None
        self.attempted = set()

    def summary(self, factor=None, jacobian=None):
        fs, js = self.factors, self.jacobians
        if factor is not None:
            fs, js = [*fs,factor], [*js,jacobian]
        return moving_summary(fs,js,self.prior,self.wheels,self.optical,working_lever_m=LEVER_M)

    def observe(self, raw, camera, factor):
        self.last_camera = camera.copy()
        if factor is None:
            return None
        self.factors = [*self.factors,factor][-WINDOW:]
        self.jacobians = [*self.jacobians,raw.jacobian.copy()][-WINDOW:]
        return self.summary()

    def choose(self, mission, robot, raw, pose):
        """Select a reachable, informative planned view using the current map."""
        routes = nav.route(mission.safe(),pose)
        if routes is None or self.last_camera is None:
            return None
        index = mission.index
        xyz, normals = index['xyz'], index['normals']
        d = np.linalg.norm(xyz[:,:2]-pose[:2],axis=1)
        ids = np.flatnonzero((d<=16.)&(xyz[:,2]<4.)&(np.linalg.norm(normals,axis=1)>.9)&(index['views']>=2))
        if not len(ids):
            return None
        valid = np.arange(index['witnesses'].shape[1])[None,:]<index['witness_count'][ids,None]
        points = index['witnesses'][ids][valid].astype(float)
        n = np.broadcast_to(normals[ids,None,:],index['witnesses'][ids].shape)[valid].astype(float)
        n /= np.linalg.norm(n,axis=1,keepdims=True)
        diversity = 1-abs(normals[ids]@self.last_camera[:3,2])
        primary = ids[np.argsort(-(diversity+.12)/(1+d[ids]/4),kind='stable')[:200]]
        sides = ids[np.argsort(abs(normals[ids,2])+.018*d[ids],kind='stable')[:80]]
        candidates = []
        for i in np.unique(np.r_[primary,sides]):
            aim = xyz[i].astype(float)
            row = int(index['rows'][i])
            cells = np.unique(nav._grid(aim[:2]+mission.ring),axis=0)
            cells = cells[((cells>=0)&(cells<np.array(nav.SHAPE))).all(1)]
            costs = routes[1][tuple(cells.T)]
            ok = np.isfinite(costs)&(costs>=1.)&(costs<=14.)
            cells,costs = cells[ok],costs[ok]
            if not len(cells):
                continue
            xy = cells*nav.STEP-nav.HALF
            # A genuinely distinct base position, not a detour to the same spot.
            origin = np.column_stack((xy,np.full(len(xy),DECK_Z)))
            direction = aim-origin
            direction /= np.linalg.norm(direction,axis=1,keepdims=True)
            normal = normals[i]/np.linalg.norm(normals[i])
            aligned = normal[None,:]*np.where(direction@normal>=0,1.,-1.)[:,None]
            for facing,standoff in ((aligned,FOCUS),(direction,FOCUS),(direction,1.7),(aligned,1.7)):
                eye = aim-facing*standoff
                reach = np.linalg.norm(eye-origin,axis=1)
                merit = reach+.12*costs
                merit[(reach>REACH+np.linalg.norm(TOOL_T_OPTICAL[:3,3]))|
                      (np.linalg.norm(xy-pose[:2],axis=1)<1.)] = np.inf
                chosen = []
                for k in np.argsort(merit,kind='stable'):
                    if not np.isfinite(merit[k]):
                        break
                    if any(np.linalg.norm(xy[k]-xy[h])<.8 for h in chosen):
                        continue
                    chosen.append(k)
                    if len(chosen)==2:
                        break
                for k in chosen:
                    if (row,*cells[k]) in self.attempted:
                        continue
                    yaw = math.atan2(aim[1]-xy[k,1],aim[0]-xy[k,0])
                    base = np.r_[xy[k],yaw]
                    orient = _look(self.last_camera[:3,:3],facing[k])
                    if orient is None:
                        continue
                    T = np.eye(4); T[:3,:3],T[:3,3] = orient,eye[k]
                    factor = projected_factor(points,n,T,base)
                    if factor is None:
                        continue
                    path = nav.extract(routes,cells[k])
                    J = transit(raw,path,yaw)
                    estimate = self.summary(factor,J)
                    sigma = estimate['final_point_std_mm']
                    # Prioritize information, with a small travel cost for ties.
                    candidates.append((sigma+.025*costs[k],i,base,path,float(costs[k]),T,estimate,tuple(cells[k]),J))
        candidates.sort(key=lambda item:item[0])
        for _, i, base, path, cost, T, estimate, cell, J in candidates[:48]:
            if self.factors:
                # Compare at the *same destination*, accounting for the extra
                # odometry uncertainty before treating a view as informative.
                empty = Factor(np.empty((0,3),int),np.empty((0,10)),np.empty(0))
                without = self.summary(empty,J)['final_point_std_mm']
                gain = without-estimate['final_point_std_mm']
                if gain<=0:
                    continue
                estimate.update(without_capture_std_mm=without,conditional_gain_mm=gain)
            obstacles = obstacles_near(mission,base)
            q = robot.ik(T,base,seed=STOW,optical=True)
            if q is None:
                continue
            deploy = robot.trajectory(STOW,q,base,obstacles)
            back = robot.trajectory(q,STOW,base,obstacles) if deploy['status']=='OK' else None
            if back is None or back['status']!='OK':
                continue
            job = mission.choice(i,base[:2],base[2],path,cost,False)
            self.attempted.add((job['row'],*cell))
            job.update(localization_camera=T.tolist(),localization_prediction=estimate,
                       localization_screened=len(candidates),localization_only=True)
            return job
        return None


class ActiveStripController(StripController):
    """Alternate short localization approaches with ordinary deficit strips."""
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.active = ActiveLocalization(self.registrar.raw)
        self.log['active_localization'] = []
        self.consecutive = 0
        self.localizing = False
        self.weak = False

    def choose_job(self,reason):
        self.localizing = False
        if self.weak and self.consecutive<2:
            job = self.active.choose(self.mission,self.robot,self.registrar.raw,self.pose)
            if job is not None:
                self.localizing = True
                self.consecutive += 1
                self.mission.log.append(dict(reason='conditional localization geometry',result='planned',plan=job))
                return job
        self.consecutive = 0
        return super().choose_job(reason)

    def approach_paths(self,job):
        if not self.localizing:
            yield from super().approach_paths(job)
            return
        # Recompute IK/trajectory after the actual estimated approach. A
        # predicted candidate is never permission to execute stale joint states.
        T = np.asarray(job['localization_camera'])
        goal = self.robot.ik(T,self.pose,seed=self.q,optical=True)
        if goal is not None:
            path = self.robot.trajectory(self.q,goal,self.pose,obstacles_near(self.mission,self.pose))
            if path['status']=='OK':
                yield path

    def exposure(self,t,optical,uncertainty):
        record,xyz = super().exposure(t,optical,uncertainty)
        camera = np.asarray(record['estimated_world_T_camera']) if record['accepted'] else optical
        factor = observed_factor(xyz,self.io.device.reference,camera,self.pose) if record['accepted'] else None
        summary = self.active.observe(self.registrar.raw,camera,factor)
        self.weak = summary is None or summary['final_point_std_mm']>3.
        self.log['active_localization'].append(dict(t=t,localization_view=self.localizing,
                  registration_accepted=bool(record['accepted']),independent_factor=factor is not None,
                  conditional=summary,weak=self.weak,used_for='route ranking only'))
        return record,xyz

    def continue_strip(self,record):
        return not self.localizing and not self.weak
