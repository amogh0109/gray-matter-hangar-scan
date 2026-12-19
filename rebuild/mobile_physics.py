"""Physics-side mobile execution. Simulator geometry is never an input to route selection."""
import math
import struct
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from . import hardware, scene_layout, p40_trial
from .engine_scene import HANGAR, stl_bytes, world_mesh, rig
from .mobile_clearance import launch_alignment
from .mobile_sweep import Sweep, MotionEvidence
from .mobile_profiles import REFERENCE, SAFETY, describe
from .mobile_rig import (ACCEL, BASE, CAMERA, CONFIG, DT, LASERS, SPEED, TURN, add_robot,
                         odometry, wheel_rates, xml, SafetyRamp)

CHECK_PERIOD = round(1 / (DT * CONFIG["test_only"]["sense_hz"]))
CONTROL_DT = CHECK_PERIOD*DT
MAX_SECONDS = CONFIG['power']['runtime_upper_s']  # ceiling only, no recharge
# Watch each waypoint or exposure individually. Allow two full turn, brake,
# one diagonal grid step and settling cycles without measured progress.
STALL_S = 2*(math.pi/TURN + TURN/CONFIG['test_only']['yaw_acceleration_rad_s2']
             + SPEED/ACCEL + .30/SPEED + 1.8 + .8)
MASK = np.array([1,0,0,0,0,0], dtype=np.uint8)
GST_LAYOUTS = p40_trial.SUPPORTED


def scene(object_path, xy, yaw, *, fixtures=True, layout=None, seed=42017, expected_ids=None,
          instrument=None, support_audit=None, mobile_profile=REFERENCE, arm_builder=None,
          fixture_provider=None,fixture_placements=None):
    """Physics model only. Mesh rays retain the true hollow building, never its hull."""
    root = ET.fromstring('<mujoco><compiler fusestatic="false"/><asset/><worldbody/></mujoco>')
    ET.SubElement(root,'option', timestep=str(DT), integrator='implicitfast')
    assets,world = root.find('asset'),root.find('worldbody')
    files = {}
    gst=False
    if fixtures:
        selected=layout or scene_layout.name()
        stations=fixture_placements if fixture_placements is not None else scene_layout.stations(selected)
        if expected_ids is not None and sorted(expected_ids)!=sorted(s['id'] for s in stations):
            raise ValueError('Mobile fixture IDs disagree with fixed acquisition')
        provider=hardware
        leica=p40_trial.is_trial(selected)
        if instrument and leica!=(instrument==p40_trial.MODEL):
            raise ValueError('Mobile scanner model disagrees with fixed acquisition')
        if leica:
            gst=selected in GST_LAYOUTS
            provider=fixture_provider or p40_trial.provider(selected)
            if any(s['inverted'] for s in stations):
                raise ValueError('Upright P40 only')
        placements=rig(stations,seed)
        if fixture_provider is None:
            files.update(provider.add_scanners(root,placements,group=0))
        else:
            # Static fixtures are visible to both wrist (0,3) and navigation
            # (0) official ray masks; group 3 is reserved for mobile geometry.
            declarations,bodies,virtual_files=provider.mjcf_parts(placements,group=0)
            assets.extend(ET.fromstring('<parts>'+declarations+'</parts>'))
            world.extend(ET.fromstring('<parts>'+bodies+'</parts>'))
            files.update(virtual_files)

    def mesh(name,raw,contact,group=0):
        files[name+'.stl']=raw
        ET.SubElement(assets,'mesh',name=name,file=name+'.stl',inertia='shell')
        ET.SubElement(world,'geom',name=name,type='mesh',mesh=name,group=str(group),
                      contype=str(int(contact)),conaffinity='0')

    raw = stl_bytes(HANGAR)
    mesh('hangar',raw,False)
    # Hangar collision partitions for this fixed-height, floor-constrained AMR.
    # Exact inner wall planes and actual interior step facets below 1 m.
    for i,(x,y) in enumerate(((40,0),(-40,0),(0,36),(0,-36))):
        ET.SubElement(world,'geom',name='hangar_wall_'+str(i),type='plane',
                      pos=f'{x} {y} 0',zaxis=f'{-x} {-y} 0',size='0 0 .01',
                      contype='1',conaffinity='0',group='4',rgba='0 0 0 0')
    facets = np.frombuffer(raw,dtype=[('n','<3f'),('v','<9f'),('a','<u2')],offset=84)
    tri = facets['v'].reshape(-1,3,3)
    low = ((tri[:,:,2].min(1)<1)&(tri[:,:,2].max(1)>.0002)&
           (tri[:,:,0].min(1)>35.4)&(tri[:,:,1].min(1)>24.))
    if low.any():
        mesh('hangar_stairs',struct.pack('<80sI',b'Stair partition',int(low.sum()))+
             facets[low].tobytes(),True,4)
    target=stl_bytes(object_path)
    mesh('object',target,True)
    if gst:
        # MuJoCo welds static bodies. Use the fixed team's triangle audit on
        # the identical installation before adding mobile joints and wall planes.
        from .engine_scene import model_from_meshes
        fixed=model_from_meshes({'hangar':raw,'object':target},provider.mjcf_parts(placements))
        audit=(fixture_provider.inspect_seating(fixed) if fixture_provider is not None
               else p40_trial.inspect(fixed,None,selected,len(placements)))
        del fixed
        if support_audit is not None:
            support_audit.update(audit,layout=selected)
        elif not audit['verified']:
            raise ValueError('Unverified GST installation or unexpected fixed contact')
    add_robot(root,xy,yaw,driven=True,mobile_profile=mobile_profile)
    if arm_builder is not None:
        arm_builder(root)
    model = mj.MjModel.from_xml_string(xml(root),files)
    data = mj.MjData(model)
    if arm_builder is not None:
        from .r08_robot import STOW, set_q
        set_q(model,data,STOW)
    mj.mj_forward(model,data)
    return model,data


def _contacts(m,d):
    """Stop on first contact step. Record all distinct pairs at that instant."""
    from .engine_contacts import intersection
    pairs,events,uncertain = set(),[],[]
    for contact in d.contact:
        i,j = map(int,contact.geom)
        if m.geom(i).name.startswith('mobile_'):
            i,j = j,i
        if not m.geom(j).name.startswith('mobile_') or (i,j) in pairs:
            continue
        pairs.add((i,j))
        parts = [m.geom(j).name,m.geom(i).name]
        record = dict(parts=parts,time=float(d.time),xyz=contact.pos.tolist())
        if m.geom_type[i] == mj.mjtGeom.mjGEOM_MESH:
            hit = intersection(world_mesh(m,d,j),world_mesh(m,d,i))
            if hit is None:
                record['kind']='MuJoCo hull contact, physical overlap unconfirmed'
                uncertain.append(record)
                continue
            record.update(xyz=hit[0].tolist(),kind=hit[1])
        else:
            record['kind']='MuJoCo inner wall contact'
        events.append(record)
    return events,uncertain


class ObjectContactGate:
    """Physics broad phase for concave objects. No outputs to navigation.

    A hull across the aircraft landing gear can span many metres of air.
    Keep native contacts on for initial containment, and whenever any actual
    triangle approaches the swept sphere enclosing every mobile mesh.
    """
    def __init__(self,m,d):
        import igl
        self.idx=m.geom('object').id
        self.mesh=world_mesh(m,d,self.idx)
        self.tree=igl.AABB()
        self.tree.init(*self.mesh)
        self.offset=np.array([0.,0.,.35-.127])
        center=d.body(BASE).xpos+self.offset
        # Planar yaw and wheel rotations. Include the swept roller extent.
        self.radius=.8
        for i in range(m.ngeom):
            if m.geom(i).name.startswith('mobile_'):
                if np.linalg.norm(world_mesh(m,d,i)[0]-center,axis=1).max()>.70:
                    raise ValueError('Mobile mesh exceeds collision broad phase')

    def update(self,m,d):
        center=d.body(BASE).xpos+self.offset
        near=self.tree.squared_distance(*self.mesh,center[None,:])[0][0] <= self.radius**2
        if near!=m.geom_contype[self.idx]:
            m.geom_contype[self.idx]=int(near)
            mj.mj_forward(m,d)


def _sensor_grids():
    # Full commercial S300 sweep, angular endpoints included. Apply the
    # Robotnik mounting window after acquisition, before planner handoff.
    laser=CONFIG['sensors'][1]
    half=laser['fov_deg'][0]/2
    step=laser['angular_resolution_deg']
    for name,(x,y,z,yaw) in zip(('S300_front','S300_rear'),LASERS):
        angles=np.deg2rad(yaw+np.arange(-half,half+.01,step))
        yield name,np.array([x,y,z]),np.column_stack((np.cos(angles),np.sin(angles),
              np.zeros(len(angles)))),laser['range_m']


GRIDS=tuple(_sensor_grids())


def observe(m,d,rng,*,raycast=None):
    """S300 local range bundles. D435 acquisition occurs only at settled poses."""
    body=d.body(BASE)
    rot=body.xmat.reshape(3,3)
    origin=body.xpos-[0,0,.127]
    bundles=[]
    counts={}
    params=CONFIG['sensors'][1]
    for name,pos,directions,(near,far) in GRIDS:
        rays=np.ascontiguousarray(directions@rot.T)
        if raycast is None:
            ids=np.empty(len(rays),np.int32)
            distances=np.empty(len(rays))
            mj.mj_multiRay(m,d,origin+rot@pos,rays.ravel(),MASK,True,-1,ids,distances,
                           None,len(rays),far)
        else:
            distances=raycast(origin+rot@pos,rays,far)
            if distances.shape!=(len(rays),) or not np.isfinite(distances).all():
                raise RuntimeError('Incomplete navigation ray bundle')
        valid=(distances>=near)&(distances<=far)
        distances+=rng.normal(0,params['sigma_floor_m'],len(distances))
        valid&=(distances>=near)&(distances<=far)&(rng.random(len(distances))>params['dropout'])
        offset=(np.arange(len(rays))-(len(rays)-1)/2)*params['angular_resolution_deg']
        valid &= abs(offset)<=params['navigation_fov_deg']/2
        points=pos+directions[valid]*distances[valid,None]
        counts[name]=len(points)
        bundles.append((pos,points))
    return np.concatenate([bundle[1] for bundle in bundles]),counts,bundles


def _rot(yaw):
    c,s = math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s],[s,c]])


def _guard(points, heading,forward=1.02):
    """Robot-local obstacle veto. No geometry labels or world pose."""
    delta = points[:,:2]
    ahead = delta@heading
    lateral = delta@np.array([-heading[1],heading[0]])
    return bool(np.any((points[:,2]>.08)&(points[:,2]<.85)&(ahead>0)&
                       (ahead<forward)&(np.abs(lateral)<.64)))



class Hooks:
    """Only execution hooks see the MuJoCo scene. Live positions use noisy odometry."""
    def __init__(self,m,d,out,stack):
        from .robot_camera import RobotCamera
        from .mobile_scan import MobileScanner
        self.out=out
        self.camera=RobotCamera(m,d,out)
        stack.callback(self.camera.close)
        self.scanner=MobileScanner(m,d,out)
        stack.callback(self.finish)
        self.next_live=0.
        self.summary=None

    def finish(self):
        self.summary=self.scanner.close()

    def space_for_scan(self):
        """Leave room for the final cloud, raw returns, audit files and disk reserve."""
        import shutil
        if not self.scanner.stops_only:
            return True
        from . import split_storage
        raw=sum(f['raw_count'] for f in self.scanner.frames)
        if split_storage.enabled(self.out):
            return split_storage.mobile_ready(self.out, self.scanner.fixed_n, raw + 1280*720)
        # 2 XYZ copies plus retained + raw provenance, allowing a full next frame.
        required=4*1024**3+12*self.scanner.fixed_n+40*(raw+1280*720)+128*1024**2
        return shutil.disk_usage(self.out).free>=required

    def publish(self,t,estimate,route,status,replans):
        import json
        import time
        temp=self.out/'live.json.part'
        payload=dict(t=round(float(t),4),xy=estimate[:2].tolist(),yaw=float(estimate[2]),
                     path=route.round(5).tolist(),status=status,replans=replans)
        temp.write_text(json.dumps(payload,allow_nan=False),encoding='utf8')
        for i in range(7):
            try:
                temp.replace(self.out/'live.json')
                return
            except PermissionError:
                if i==6:
                    raise
                time.sleep(.002*2**i)

    def capture(self,t,estimate,explorer,force=False):
        self.camera.capture(t,force=force)
        if force or t>=self.next_live:
            self.publish(t,estimate,explorer.old,explorer.status,len(explorer.log))
            self.next_live=t+.4
        if force:
            frame=self.scanner.capture(t,tuple(map(float,estimate)),force=True)
            depth=self.scanner.last_depth_mm
            local=self.scanner.last_local_xyz
            if (depth is None or depth.dtype!=np.uint16 or depth.shape!=(720,1280)
                    or local.shape!=(np.count_nonzero(depth),3) or frame is None):
                raise ValueError('Controller requires complete native D435 depth and measured valid XYZ')
            return frame


def _depth_captions(key):
    camera = describe(key)['camera']
    return dict(limitation=f'{camera} depth registration is experimental. See fusion.json.',
                inspection=f'{camera} proximity under odometry. See fusion.json for registered points.',
                mode=f'Full S300 motion sweeps, native {camera} at measured stationary poses')


def drive(m,d,route,stops,initial,report,seed=127,limit=MAX_SECONDS,*,explorer=None,hooks=None,
          guard=None, motion_file=None):
    """Bounded sense/plan/drive loop. Commands see only measurements and odometry."""
    captions=_depth_captions(report.get('mobile_profile',REFERENCE))
    rng=np.random.default_rng(seed)
    estimate=np.array(initial,float)
    previous=d.sensordata.copy()
    scales=rng.normal(1.,CONFIG['test_only']['encoder_scale_sigma'],4)
    route=np.asarray(route)
    record,inspections,visited=[],[],[]
    recent=[]
    velocity=np.zeros(2)
    omega=0.
    cfg=CONFIG['power']
    limit=min(limit,cfg['runtime_upper_s'])
    trial='mission_budget' in report
    if trial and report['mobile_profile']!=SAFETY:
        raise ValueError('Trial requires the Safety profile')
    ramp=SafetyRamp(m,d) if trial else None
    advance=ramp.advance if ramp else mj.mj_step
    brake_s=ramp.brake_s if ramp else 1.8
    command_accel=ramp.accel if ramp else ACCEL
    command_speed=ramp.speed if ramp else SPEED
    yaw_accel=ramp.yaw_accel if ramp else CONFIG['test_only']['yaw_acceleration_rad_s2']
    if ramp:
        report['motion_limits']=ramp.info
        if limit < brake_s+2*CONTROL_DT:
            raise ValueError('Insufficient trial braking window')
    counts={name:0 for name,*_ in GRIDS}
    frames=0
    camera_views=0
    camera_valid=0
    reason=('Robot runtime upper bound reached' if limit>=MAX_SECONDS else
            'Explicit diagnostic duration reached')
    if trial and limit==report['mission_budget']['drive_limit_s']:
        reason='Hold: all-powered simulation budget reached'
    last_progress=0.
    pending='Search measured free space for first reachable view'
    stopping=False
    braking_until=0.
    sweep=[]
    target=1
    settling=0
    gate=ObjectContactGate(m,d)
    guard = guard or Sweep(m,d)
    report['sweep'] = guard.stats
    evidence = MotionEvidence(motion_file,m,d,guard.stats) if motion_file else None
    prior, prior_t = d.qpos.copy(), float(d.time)
    last_vel = d.qvel.copy()
    peak_speed = np.abs(last_vel)
    low_accel, high_accel = np.zeros_like(last_vel),np.zeros_like(last_vel)
    peak_planar_accel=0.

    def log_pose():
        nonlocal previous
        enc=d.sensordata.copy()
        motion=odometry((enc-previous)*scales)
        previous=enc
        estimate[:2]+=_rot(estimate[2]+motion[2]/2)@motion[:2]
        estimate[2]+=motion[2]
        body=d.body(BASE)
        record.append(dict(time=round(float(d.time),4),xy=body.xpos[:2].round(5).tolist(),
                           yaw=math.atan2(body.xmat[3],body.xmat[0]),
                           wheels=enc.round(5).tolist(),estimated=estimate.round(5).tolist()))

    steps = int(limit/DT)
    for step in range(steps+1):
        if step:
            # mj_step advances qpos, but its contact data still describes
            # the preceding state. Check the entire attempted increment
            # before the next observation, planner update or capture.
            accel = (d.qvel-last_vel)/DT
            if ramp:
                peak_planar_accel=max(peak_planar_accel,math.hypot(*accel[:2]))
            np.minimum(low_accel,accel,out=low_accel)
            np.maximum(high_accel,accel,out=high_accel)
            np.maximum(peak_speed,np.abs(d.qvel),out=peak_speed)
            last_vel[:] = d.qvel
            events,suspect,stop = guard.check(prior,d.qpos,prior_t,float(d.time),evidence)
            if events or suspect:
                report.update(collisions=events,hull_stops=suspect)
                reason='Swept collision stop' if events else 'Conservative swept stop'
                d.qpos[:] = prior + stop*(d.qpos-prior)
                d.time = prior_t + stop*(d.time-prior_t)
                d.qvel[:] = 0.
                d.ctrl[:] = 0.
                mj.mj_forward(m,d)
                log_pose()
                break
            prior[:] = d.qpos
            prior_t = float(d.time)
            gate.update(m,d)
        if d.ncon or not step:
            events,suspect=_contacts(m,d)
            if not step and not events and suspect:
                gate.update(m,d)
                events,suspect=_contacts(m,d)
            if not step and not events:
                events=guard.launch(d)
            if events or suspect:
                report.update(collisions=events,hull_stops=suspect)
                reason='Collision stop' if events else 'Conservative hull stop'
                log_pose()
                break
        if step==steps:
            mj.mj_forward(m,d)
            log_pose()
            break
        if step%CHECK_PERIOD:
            advance(m,d)
            continue
        mj.mj_forward(m,d)
        log_pose()
        t=round(float(d.time),5)
        if stopping and t>=braking_until:
            break
        hits,seen,bundles=observe(m,d,rng)
        if frames==0:
            # Correct the prior once, before any mobile scanner sample.
            # No solver result is fed back as an odometry discontinuity.
            laser=hits
            estimate[:],alignment=launch_alignment(estimate,laser)
            alignment['laser_xy_m']=laser[:,:2].tolist()
            alignment['t']=t
            report['localization']=alignment
            record[-1]['estimated']=estimate.round(5).tolist()
        recent.append(estimate.copy())
        recent=recent[-5:]
        for name,n in seen.items():
            counts[name]+=n
        frames+=1
        rot=_rot(estimate[2])
        if explorer is None:
            raise ValueError('Measured exploration state required')
        mapped_this_tick = frames%3==1 or bool(pending)
        if mapped_this_tick:
            explorer.map.observe(estimate,rot,bundles,t=t)
        # A no-return sweep supplies no free evidence. Advance only on
        # the previously confirmed graph, never from a negative detection.
        timeout=limit-(brake_s+2*CONTROL_DT if ramp else 2.)
        if not stopping and (t>=timeout or not bundles):
            if not bundles:
                reason='Hold: no valid onboard observations'
            stopping=True
            braking_until=t+brake_s
        if pending and not stopping and t>=braking_until:
            if hooks and not hooks.space_for_scan():
                explorer.status='Hold: reserve disk for measured evidence and merged cloud'
                result=None
            else:
                result=explorer.choose(estimate,t,pending)
            if result is None:
                reason=explorer.status
                stopping=True
                braking_until=t+brake_s
            else:
                route,yaw=result
                sweep=[yaw-.65,yaw+.65,yaw] if explorer.goal is None else [yaw]
                pending=None
                target=1
                settling=0
                last_progress=t
        if stopping or pending:
            if hooks:
                hooks.capture(t,estimate,explorer)
            if ramp:
                ramp.command(0.,0.,0.,estimate[2])
            else:
                d.ctrl[:]=0.
            advance(m,d)
            continue
        while target<len(route)-1 and np.linalg.norm(route[target]-estimate[:2])<.065:
            target+=1
            last_progress=t
        delta=route[target]-estimate[:2]
        dist=np.linalg.norm(delta)
        terminal=target==len(route)-1
        desired=math.atan2(delta[1],delta[0])
        if terminal and dist<.08:
            desired=sweep[0]
            if explorer.goal is not None:
                # Recenter the optical axis on the measured target at the
                # actual encoder estimate, including the lateral mount offset.
                aim_delta=np.asarray(explorer.goal['aim'][:2])-estimate[:2]
                desired=math.atan2(aim_delta[1],aim_delta[0])-math.asin(
                    CAMERA[1]/max(.35,np.linalg.norm(aim_delta)))
        error=math.remainder(desired-estimate[2],2*math.pi)
        remaining=dist
        unit=delta/max(dist,1e-8)
        for k in range(target,min(target+3,len(route)-1)):
            edge=route[k+1]-route[k]
            if unit@edge<.95*np.linalg.norm(edge):
                break
            remaining+=np.linalg.norm(edge)
        goal=min(command_speed,math.sqrt(2*command_accel*max(0.,remaining-.025)))
        if dist<.06 or abs(error)>.30:
            goal=0.
        dv=goal*unit-velocity
        velocity+=dv*min(1.,command_accel*CONTROL_DT/max(1e-9,np.linalg.norm(dv)))
        dw=yaw_accel*CONTROL_DT
        omega+=float(np.clip(np.clip(1.2*error,-TURN,TURN)-omega,-dw,dw))
        local=rot.T@velocity
        near=np.linalg.norm(local)>.001 and _guard(hits,local/np.linalg.norm(local),
                                                   ramp.forward if ramp else 1.02)
        if ramp and not near:
            previous_local=rot.T@ramp.reference[:2]
            mag=np.linalg.norm(previous_local)
            near=mag>.001 and _guard(hits,previous_local/mag,ramp.forward)
        if t-last_progress>STALL_S:
            reason='Hold: no waypoint or settled exposure progress'
            stopping=True
            braking_until=t+brake_s
        elif np.linalg.norm(route-estimate[:2],axis=1).min()>.23:
            reason='Hold: encoder estimate outside route margin'
            stopping=True
            braking_until=t+brake_s
        elif near or explorer.map.obstructed(route[target:target+6]):
            pending='Obstacle observed, brake and reroute on verified cells'
            if near:
                explorer.map.observe(estimate,rot,bundles,emergency=True,t=t)
                if not explorer.veto_step(estimate,route[target:]):
                    pending=reason='Hold: guarded at last verified waypoint'
                    stopping=True
            explorer.log[-1].update(outcome=pending,ended=t,map_after=explorer.map.stats())
            explorer.status=pending
            braking_until=t+brake_s
        at_goal=(not pending and not stopping and terminal and dist<.08 and
                 np.linalg.norm(velocity)<.005 and abs(error)<.008 and abs(omega)<.012)
        settling=settling+1 if at_goal else 0
        drift=np.asarray(recent)-estimate
        drift_xy=float(np.linalg.norm(drift[:,:2],axis=1).max())
        drift_yaw=float(np.abs(drift[:,2]).max())
        force=bool(at_goal and (settling-1)*CONTROL_DT>=.8 and len(recent)==5
                   and drift_xy<.0004 and drift_yaw<.0004)
        scan=hooks.capture(t,estimate,explorer,force=force) if hooks else None
        if force:
            last_progress=t
            settling=0
            if hooks is None:
                raise RuntimeError('Settled acquisition requires native D435 hook')
            depth_hits=hooks.scanner.last_local_xyz
            image=hooks.scanner.last_depth_mm
            camera_views+=1
            camera_valid+=len(depth_hits)
            explorer.map.observe(estimate,rot,[(np.asarray(CAMERA),depth_hits)],t=t,image=image)
            feedback=explorer.update_depth(estimate,rot,depth_hits)
            inspection=None
            if explorer.goal is not None:
                job=explorer.goal
                if job['index'] not in visited:
                    visited.append(job['index'])
                aim=np.asarray(job['aim'])-[*estimate[:2],0.]
                aim[:2]=aim[:2]@rot
                distances=np.linalg.norm(depth_hits-aim,axis=1)
                inspection=dict(index=job['index'],time=t,depth_rays=image.size,
                                valid_depth=len(depth_hits),
                                closest_depth_to_aim_m=float(distances.min()) if len(distances) else None,
                                nearby_depth_returns=int((distances<.20).sum()),search_radius_m=.20,
                                comment=captions['inspection'])
                inspections.append(inspection)
                # One paired same-pose capture to test repeatability before
                # spending subsequent exposures on novel bearings.
                if (not explorer.repeated and scan['added']>0 and t+3<limit
                        and feedback['foreground_samples']>100):
                    sweep.append(sweep[0])
                    explorer.repeated=True
            explorer.log[-1].setdefault('captures',[]).append(dict(t=t,yaw=estimate[2],
                        estimated_pose=estimate.tolist(),drift_window_s=4*CONTROL_DT,
                        drift_xy_m=drift_xy,drift_yaw_rad=drift_yaw,aim_error_rad=error,
                        valid=len(depth_hits),added=scan.get('added') if scan else None,
                        **feedback))
            sweep.pop(0)
            if not sweep:
                pending=explorer.complete(estimate,t,inspection,scan)
        if stopping or pending or at_goal:
            d.ctrl[:]=0.
            velocity[:]=0.
            omega=0.
        else:
            d.ctrl[:3]=[*velocity,omega]
            d.ctrl[3:]=wheel_rates(*local,omega)
        if ramp:
            ramp.command(*d.ctrl[:3],estimate[2])
        advance(m,d)
    d.ctrl[:]=0.
    if evidence:
        evidence.finish()
    guard.stats['attempted_motion'] = dict(
        joints=[m.joint(i).name for i in range(m.njnt)],
        units='SI, metres and radians, per integrated step before any rollback',
        peak_abs_rate=peak_speed.tolist(),min_acceleration=low_accel.tolist(),
        max_acceleration=high_accel.tolist(), actuator_force_limits=m.actuator_forcerange.tolist())
    if ramp:
        peak_acc=np.maximum(abs(low_accel),abs(high_accel))
        ramp.info.update(observed_peak_planar_m_s2=peak_planar_accel,
                         observed_peak_yaw_rad_s2=float(peak_acc[2]),
                         observed_peak_wheel_rad_s2=float(max(peak_acc[3:])),
                         operational_caps_met=bool(peak_planar_accel<=ACCEL+1e-6 and
                             peak_acc[2]<=CONFIG['test_only']['yaw_acceleration_rad_s2']+1e-6
                             and max(peak_acc[3:])<=report['mobile_hardware']['wheel_acceleration_reference_rad_s2']+1e-6))
    if explorer:
        if explorer.log and explorer.log[-1]['outcome']=='in progress':
            explorer.log[-1].update(outcome=reason,ended=round(float(d.time),4))
        report['evidence'].update(map_final=explorer.map.stats(),frontier_sweeps=len(explorer.looks),
                unresolved_aims=[job['index'] for job in explorer.jobs],
                vetoed_cells=int(explorer.veto.sum()),progress_watchdog_s=STALL_S,
                execution_ceiling_s=limit)
        if hooks:
            hooks.publish(d.time,estimate,explorer.old,reason,len(explorer.log))
    report.update(status=reason,executed=[r['xy'] for r in record],trajectory=record,
                  executed_distance_m=float(np.linalg.norm(np.diff([r['xy'] for r in record],axis=0),axis=1).sum()),
                  visited=visited,inspections=inspections,duration_s=round(float(d.time),4),
                  battery=dict(runtime_upper_s=cfg['runtime_upper_s'],charge_s=cfg['charge_s'],
                               elapsed_s=round(float(d.time),4),soc=None),
                  sensing=dict(frames=frames,valid=counts,mode=captions['mode'],
                               camera_views=camera_views,camera_valid=camera_valid,camera_rays_per_frame=1280*720,
                               hz=1/CONTROL_DT,rays_per_frame={n:len(v) for n,_,v,_ in GRIDS}))


def check_route(object_path,out,report,*,limit_s=None):
    """Allow geometry only inside the physics scene, after building the observation map."""
    from contextlib import ExitStack
    from .mobile_explore import Explorer
    if limit_s is not None and not (4. <= limit_s <= MAX_SECONDS):
        raise ValueError(f'Bounded motion test requires 4 to {MAX_SECONDS} seconds')
    path=np.asarray(report['path'])
    import json
    meta=out/'run.json'
    run=json.loads(meta.read_text(encoding='utf8')) if meta.exists() else {}
    key=run.get('mobile_profile',REFERENCE)
    evidence=dict(reason='no low PLY goals')
    report.update(evidence=evidence,collisions=[],hull_stops=[],trajectory=[],executed=[],
                  duration_s=0.,visited=[],physics='MuJoCo '+mj.__version__,
                  limitations=['Experimental planar drive and noisy encoder estimates.',
                               _depth_captions(key)['limitation'],
                               'Swept external contact guard on planar joint increments. No autonomous charging.'])
    if not (out/'scan.ply').is_file():
        report['status']='Hold: no local fixed PLY and clearance evidence'
        return
    explorer=Explorer(out,report) if len(path) else None
    if explorer:
        n,report['evidence']=explorer.map.route_evidence(path)
    nominal=np.asarray(report['launch'])
    rng=np.random.default_rng(811)
    assumptions=CONFIG['test_only']
    xy=nominal+rng.normal(0.,assumptions['initial_xy_sigma_m'],2)
    yaw=rng.normal(0.,math.radians(assumptions['initial_yaw_sigma_deg']))
    audit={}
    selected=run.get('layout','raised-nine')
    report.update(mobile_profile=key,mobile_hardware=describe(key))
    if key==SAFETY and selected=='trial-p40-gst' and run.get('profile')=='1/1':
        from .energy import preflight,trial_enabled,trial_budget
        if trial_enabled():
            checked=preflight()
            budget=checked.get('mission_budget')
            if (not budget or checked['status']=='HOLD_FAILED' or
                    not budget['within_simulation_budget'] or
                    run.get('acquisition',{}).get('sample_time_estimate_s')!=budget['simultaneous_scan_s']):
                raise ValueError('Hold: Safety timing or budget check failed')
            report['mission_budget']=budget
            limit_s=min(limit_s or MAX_SECONDS,budget['drive_limit_s'])
    m,d=scene(object_path,xy,yaw,layout=selected,seed=run.get('native_seed',42017),
              instrument=run.get('model'),
              support_audit=audit,mobile_profile=key,
              expected_ids=[s['id'] for s in run['stations']] if 'stations' in run else None)
    if audit:
        # Never use a head-only measurement set in a physical support layout.
        # Check the immutable fixed-stage seats against the new physics model.
        acq=run.get('acquisition',{})
        source=out/'physics-seating.json'
        fixed=json.loads(source.read_text(encoding='utf8')) if source.is_file() else {}
        def seats(record):
            return sorted((tuple(a['parts']),a['deck_z_m'],tuple(a['xyz']))
                          for a in record.get('planned_seating',[]))
        matched=bool(acq.get('support_check')==source.name and acq.get('verified_seats')==48
                     and fixed.get('verified') and not fixed.get('collisions')
                     and seats(fixed)==seats(audit))
        audit['fixed_stage_match']=matched
        # Seat coordinates are physical review data only, separate from odometry.
        log=out/'mobile-physics-seating.json'
        log.write_text(json.dumps(audit,indent=2,allow_nan=False),encoding='utf8')
        report['support_audit']=dict(file=log.name,verified=audit['verified'],
            fixed_stage_match=matched,raw_count=len(audit['raw_events']),
            planned_count=len(audit['planned_seating']))
        # The only planned contacts are the level, confirmed pad/deck seats.
        # A rover touching any fixture (including a seated pad) always stops.
        events,suspect=_contacts(m,d)
        report['collisions']=audit['collisions']+events
        report['hull_stops']=suspect
        if not matched or not audit['verified'] or events or suspect:
            report['status']='Hold: GST installation or launch contact check failed'
            return
    guard=Sweep(m,d)
    report['sweep']=guard.stats
    if not (explorer and n):
        events,suspect=_contacts(m,d)
        events=events or guard.launch(d)
        if events or suspect:
            report.update(status='Hold: launch contact',collisions=events,hull_stops=suspect)
            return
    with ExitStack() as stack:
        hooks=Hooks(m,d,out,stack)
        if hooks.scanner.sensor['variant'] != report['mobile_hardware']['camera']:
            raise ValueError('Mobile optics disagree with recorded rig profile')
        if explorer and n:
            motion=stack.enter_context((out/'mobile-physics-motion.bin').open('wb'))
            drive(m,d,path,report['stops'],[*nominal,0.],report,
                  limit=limit_s or MAX_SECONDS,explorer=explorer,hooks=hooks,
                  guard=guard,motion_file=motion)
            if 'mission_budget' in report:
                report['mission_budget']=trial_budget(budget['known_powered_delay_s'],report['duration_s'])
        else:
            if explorer:
                report['status']='Hold: no verified staging footprint'
            hooks.publish(0.,np.array([*nominal,0.]),path,report['status'],0)
    if hooks.summary is not None:
        report['points']=int(hooks.summary['mobile_points'])
        report['fusion']='fusion.json'

