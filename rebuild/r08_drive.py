"""Guarded engineering drive. Physics side isolated from measured controller."""
import os
import math
from pathlib import Path
import shutil

import numpy as np

from .r08_plan import Mission, LAUNCH, STEP, SHAPE, _grid, STOW_SCREEN
from .mobile_clearance import launch_alignment
from .mobile_rig import CONFIG
from .r08_robot import Robot, STOW, add_arm
from .r08_mount import attach, TOOL_T_OPTICAL
from .r08_motion import Motion, SPEED, ACCEL, TURN, TICK
from .r08_capture import LAYOUT, IDS, SEED, save, digest
from .mobile_profiles import SAFETY


class Hold(RuntimeError):
    pass


def turn(a):
    return math.atan2(math.sin(a),math.cos(a))


def rotate(yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s],[s,c]])


def physics(source):
    """Only this boundary instantiates the aircraft. No poses leave through the sensing API."""
    from .mobile_physics import scene
    cfg=CONFIG['test_only']
    rng=np.random.default_rng(811)
    launch=LAUNCH+rng.normal(0,cfg['initial_xy_sigma_m'],2)
    yaw=rng.normal(0,math.radians(cfg['initial_yaw_sigma_deg']))
    audit={}
    m,d=scene(source,launch,yaw,layout=LAYOUT,seed=SEED,expected_ids=IDS,
              instrument='Leica ScanStation P40',support_audit=audit,mobile_profile=SAFETY,
              arm_builder=lambda root:add_arm(root,tool=attach))
    if not audit['verified'] or len(audit['planned_seating'])!=45 or audit['collisions']:
        raise Hold('Unverified support clearance')
    return m,d,audit


class Instrument:
    """The controller receives scans, encoder estimates and operational stop flags only."""
    def __init__(self,m,d,scanner):
        self.motion=Motion(m,d)
        self.device=scanner
        self.rng=np.random.default_rng(129)
        self.samples=[]
        self.counts=[]
        self.model=m
        self.data=d
        self.telemetry_bytes=0
        self.navigation_rays=[]

    def sweep(self):
        from .mobile_physics import observe,GRIDS
        adapter=self.device.camera._rays
        if not adapter.device.is_cuda:
            raise Hold('CUDA required for S300 navigation')
        adapter.refit(self.model,self.data)
        xyz,counts,_=observe(self.model,self.data,self.rng,raycast=adapter.navigation)
        expected=sum(len(directions) for _,_,directions,_ in GRIDS)
        if adapter.count!=expected:
            raise Hold('Incomplete S300 native GPU sweep')
        self.navigation_rays.append(expected)
        if len(counts)!=2 or sum(counts.values())!=len(xyz) or not np.isfinite(xyz).all():
            raise Hold('S300 frame integrity failure')
        self.counts.append(counts)
        self.samples.append(xyz.astype('<f4'))
        self.telemetry_bytes+=self.samples[-1].nbytes
        return xyz

    def tick(self,v,yaw):
        return self.motion.travel(v,yaw)

    def actuate(self,path):
        return self.motion.execute(path)

    def wait(self,t):
        return self.motion.hold(t)

    def exposure(self,t,T,sigmas):
        if self.device is None:
            raise Hold("No scanner configured for this diagnostic")
        if not self.motion.stationary:
            raise Hold("Exposure refused before settling")
        record=self.device.capture(t,T,settled_s=1.,uncertainty_m=sigmas[0],uncertainty_rad=sigmas[1])
        return record,self.device.last_world_xyz


class Controller:
    def __init__(self,index,io,log,progress,limit,view_limit):
        self.mission=Mission(index)
        self.io=io
        self.log=log
        self.log.update(replans=self.mission.log,estimates=[],observations=[],arm_plans=[])
        self.progress=progress
        self.robot=Robot(tool=attach,tool_T_optical=TOOL_T_OPTICAL)
        self.limit=limit
        self.view_limit=view_limit
        self.t=0.
        self.q=STOW.copy()
        self.travel=0.
        self.stationary=False
        self.pose,log['launch_fit']=launch_alignment([*LAUNCH,0.],io.sweep())
        self.accept(io.wait(1.))

    def accept(self,state):
        dx,dy,da=state['delta']
        self.pose[:2]+=rotate(self.pose[2])@[dx,dy]
        self.pose[2]=turn(self.pose[2]+da)
        self.travel+=math.hypot(dx,dy)
        self.t=float(state['t'])
        self.q=np.array(state['q'])
        self.stationary=bool(state['stationary'])
        self.log['estimates'].append(dict(t=self.t,pose=self.pose.tolist(),q=self.q.tolist()))
        if state['status']!='OK':
            raise Hold(state['reason'])

    def priors(self):
        cfg=CONFIG['test_only']
        # Retain the unresolved launch tangent and systematic encoder scale.
        yaw=math.radians(cfg['initial_yaw_sigma_deg'])
        xy=math.hypot(cfg['initial_xy_sigma_m'],self.travel*cfg['encoder_scale_sigma'],self.travel*yaw)
        return xy,yaw

    def brake(self):
        for _ in range(60):
            self.accept(self.io.tick([0.,0.,0.],self.pose[2]))
            if self.stationary:
                return
        raise Hold('Braking did not settle')

    def follow(self,job):
        path=np.asarray(job['path'])
        i=0
        while self.t<self.limit-5:
            points=self.io.sweep()
            # Both S300 scans can be valid with no obstacle inside range.
            # No-return adds zero clearance. Stay within P40-supported cells.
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
                direction=delta/max(distance,1.e-9)
                local=direction@rotate(self.pose[2])
                ahead=points[:,:2]@local
                lateral=points[:,:2]@np.array([-local[1],local[0]])
                # Includes >.29 m braking allowance and measured localization spread.
                margin=1.1+2*self.priors()[0]
                if np.any((ahead>0)&(ahead<margin)&(abs(lateral)<.75)):
                    self.brake()
                    return False
            # Track a short look-ahead on already supported graph edges.
            k=min(i+1,len(path)-1)
            vec=path[k]-self.pose[:2]
            norm=np.linalg.norm(vec)
            speed=min(.90*SPEED,math.sqrt(1.1*ACCEL*norm),1.2*norm)
            v=vec*(speed/max(norm,1.e-8))
            omega=float(np.clip(1.1*angle,-.85*TURN,.85*TURN))
            self.accept(self.io.tick([*v,omega],self.pose[2]))
        self.brake()
        raise Hold('Drive budget reached')

    def run(self,ready):
        reason='initial measured map'
        # The strict mission can exhaust the finite measured frontier.
        # Each row has at most three attempts with distinct bearing sectors.
        for _ in range(36 if self.view_limit is not None else 3*len(self.mission.rows)):
            if self.t>=self.limit-10:
                return 'Powered interval complete'
            if self.view_limit is not None and len(self.log['observations'])>=self.view_limit:
                return 'Bounded experiment finished'
            if not ready():
                return 'Reserve hold before approach'
            job=self.mission.choose(self.pose,reason)
            if not job:
                return 'No remaining supported approach'
            hypothetical=np.array([*job['xy'],job['yaw']])
            if not self.robot.aim(job['aim'],hypothetical,seed=self.q,optical=True):
                reason='No feasible optical IK from proposed bearing'
                self.mission.feedback(job,dict(accepted=False,reason=reason),[])
                continue
            self.progress(f"Measured row {job['row']}, approach {job['travel_m']:.2f} m")
            if not self.follow(job):
                reason='S300 veto, replan'
                self.mission.feedback(job,dict(accepted=False,reason=reason),[])
                continue
            self.progress(f'Stopped at {self.t:.2f} s. Computing a measured-clear arm trajectory')
            path=next(self.mission.arm_paths(self.robot,job,self.pose,self.q),None)
            if not path:
                reason='No measured-clear wrist trajectory, retry bearing'
                self.mission.feedback(job,dict(accepted=False,reason=reason),[])
                continue
            if self.t+2*path['duration_s']+6>self.limit:
                return 'Insufficient time for outbound and stow'
            if not ready():
                return 'Data reserve hold before wrist deployment'
            self.log['arm_plans'].append(dict(t=self.t,row=job['row'],motion='outbound',path=path))
            self.accept(self.io.actuate(path))
            if not self.stationary:
                raise Hold('Arm not settled')
            optical=self.robot.fk(self.q,self.pose,optical=True)
            uncertainty=self.robot.uncertainty(self.q,*self.priors())
            self.progress(f'MR130 settled at {self.t:.2f} s. Capturing all 2,448 by 2,048 pixels')
            record,xyz=self.io.exposure(self.t,optical,uncertainty)
            self.accept(self.io.wait(1.5))
            n=self.mission.feedback(job,record,xyz)
            reason='Confirmed measured detail' if n else 'No corroboration, change bearing'
            self.log['observations'].append(dict(row=job['row'],t=self.t-1.5,verified_bins=n,
                accepted=bool(record['accepted']),points=int(record['points']),reason=record.get('reason',''),
                estimated_world_T_camera=optical.tolist(),priors=list(uncertainty)))
            self.progress(f"{reason}. {record['points']} new registered rows. {record.get('reason','')}. "
                          f"Capture and registration {record.get('wall_s',0):.2f} s wall")
            if 'crosscheck' in record:
                cc=record['crosscheck']
                self.progress(f"CPU-check {cc['probes']} directions, {cc['hit_disagreements']} hit disagreements, "
                              f"{cc['over_projector_tolerance']} beyond 0.25 mm")
            obstacles=[self.mission.index['landmarks'],*self.mission.seen]
            back=self.robot.trajectory(self.q,STOW,self.pose,np.concatenate(obstacles))
            if back['status']!='OK':
                raise Hold('No measured-clear return to stow: '+back['reason'])
            self.log['arm_plans'].append(dict(t=self.t,row=job['row'],motion='stow',path=back))
            self.accept(self.io.actuate(back))
        return 'Planning budget reached'


def seal(out,fusion):
    """Seal one binary PLY export. Retain the original, separate measurements."""
    from . import merged_stream
    data=merged_stream.build(out,count=fusion['merged_points'])
    tmp=out/'merged.index.tmp'
    with tmp.open('xb') as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    tmp.rename(out/merged_stream.INDEX)
    stream=merged_stream.load(out,out/merged_stream.INDEX)
    if stream.rows!=(fusion['fixed_points'],fusion['mobile_points']):
        raise ValueError('PLY count mismatch')
    save(out/'summary.json',dict(merged_index_sha256=stream.index_digest,merged_sha256=stream.digest,
         merged_bytes=stream.size,points=sum(stream.rows),files={**fusion['sha256'],
         **{p:digest(out/p) for p in ('motion.json','fusion.json','run.json','mobile-physics-seating.json')}}))


def execute(source,job,progress=print,*,limit_s=240.,view_limit=6,backend='mujoco_warp',reference=None):
    from .r08_sensor import MR130
    from .r08_hardware import validate
    from .r08_nav import read
    from .r08_strict_mission import require_cuda
    if backend!='mujoco_warp':
        raise ValueError('CUDA required; CPU R08 simulation disabled')
    require_cuda()
    job=Path(job)
    out=job/'combined'
    hardware=validate(IDS)
    if not hardware['simulation_eligible']:
        raise Hold('Hardware evidence incomplete')
    run=read(out/'run.json')
    if any(read(job/('pass'+str(i))/'request.json')['upload_sha256']!=digest(source) for i in (0,1)):
        raise ValueError('Upload changed since acquisition')
    if run['installed_ids']!=list(IDS) or run['layout']!=LAYOUT or run['duration_s']<600:
        raise Hold("Unsupported layout or warmup")
    compact=run.get('compact',False)
    if not compact:
        raise ValueError('R08 requires official compact fixed measurements')
    if not compact and (not 12<=limit_s<=900 or not 1<=view_limit<=24):
        raise ValueError('Invalid experiment budget')
    if compact:
        from .r08_hardware import inventory
        if (run['engine']!='mujoco_warp.rays' or
            not 12<=limit_s<=inventory()['power']['catalogue_max_runtime_s']-run['duration_s']):
            raise ValueError('Invalid engine or powered interval')
    index=dict(np.load(job/'mission.npz',allow_pickle=False))
    m,d,audit=physics(source)
    save(out/'mobile-physics-seating.json',audit)
    io=Instrument(m,d,None)
    driver=io.motion
    log=dict(physical_dispatch=False,warmup_s=600,warmup_parallel_with_fixed=True,
             envelope=driver.envelope,limit_s=limit_s,view_limit=view_limit,backend=backend)
    # The launcher may reserve space for a concurrent writer. This can
    # increase the storage floor only, never lower the per-exposure guard.
    shared=max(0,int(os.getenv('GRAYMATTER_R08_WRITER_BYTES','0'))) if compact else 0
    log['other_writer_reserve_bytes']=shared
    indexed=compact and os.getenv('GRAYMATTER_R08_PIXEL_STORAGE')=='paired'
    if indexed:
        from .r08_pixels import paired,FRAME_BOUND,FLOOR,CACHE_RESERVE
        secondary=paired(out).parent
        log['measured_wrist_storage']='paired'
    def ready():
        if compact:
            # Reserve next native image, one uint32 index and full XYZ per pixel,
            # accumulated safety data, JSON trace growth and index files.
            required=(8<<30)+shared+io.telemetry_bytes+len(driver.trace)*3000+75_000_000
            if indexed:
                if shutil.disk_usage(secondary).free<=FLOOR+CACHE_RESERVE+FRAME_BOUND:
                    return False
                required+=FRAME_BOUND
            else:
                required+=100_270_080
            return (shutil.disk_usage(out).free>required and io.telemetry_bytes<384*1024**2)
        return shutil.disk_usage(out).free>9*1024**3
    try:
        if driver.envelope['height_m']>STOW_SCREEN or driver.envelope['radius_m']+.29+.10>1.10:
            raise Hold("Stowed assembly outside sampled travel envelope")
        if driver.events:
            raise Hold('Contact at launch')
        if not ready():
            raise Hold("Storage before MR130")
        io.device=MR130(m,d,out,site='mr130_optical',backend=backend,reference=reference,indexed=indexed)
        progress(f'Measured reference ready. Selected {backend} for the wrist')
        control=Controller(index,io,log,progress,limit_s,view_limit)
        log['status']=control.run(ready)
    except Hold as e:
        log['status']='HOLD: '+str(e)
    finally:
        log.update(trace=driver.trace,events=driver.events,stats=driver.stats,
                   s300_counts=io.counts,s300_ray_engine='mujoco_warp.rays',s300_ray_device='cuda:0',
                   s300_native_rays=io.navigation_rays,duration_s=float(d.time))
        save(out/'motion.json',log)
        if io.samples:
            with (out/'s300.npz').open('xb') as f:
                np.savez(f,points=np.concatenate(io.samples),lengths=list(map(len,io.samples)))
        if io.device is not None:
            data=io.device.close(merge=False)
            if compact:
                from .r08_compact_bridge import seal as save_stream
                progress('Verifying all calibrated rows and sealing both PLY export digests')
                save_stream(out,data)
            else:
                seal(out,data)
    return log
