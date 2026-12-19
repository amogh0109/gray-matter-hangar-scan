"""Physics-side Release 08 base and arm controller. No contact witnesses to IK.
The internal MuJoCo motor controller compensates gravity and inertia. Planning
receives only a simulated encoder reading and odometry delta at each tick.
"""
import math
import numpy as np
import mujoco as mj
from scipy.interpolate import BPoly

from .mobile_rig import BASE, DT, CONFIG, wheel_rates, odometry
from .r08_guard import Guard, _record
from .r08_robot import STOW, JOINTS, LIMIT, MOVEJ_A, MOVEJ_V, Q_STRESS, read_q, TOOL, MASS_CAP

SPEED, ACCEL, TURN, YAW_ACCEL, TICK = .24,.12,.24,.20,.1

class Motion:
    def __init__(self,model,data,seed=127):
        self.m,self.d=m,d=model,data
        self.driven=m.nv==13
        self.nbase=7 if self.driven else 4
        if (m.nv not in (10,13) or abs(m.opt.timestep-DT)>1e-10 or
            [m.joint(i).name for i in range(m.njnt)][-6:]!=list(JOINTS) or
            [m.actuator(i).name for i in range(m.nu)][-6:]!=list(JOINTS)):
            raise ValueError('Expected commissioned R08 simulation axes and timestep')
        if m.body_subtreemass[m.body(TOOL).id]>MASS_CAP:
            raise ValueError('UR12e payload exceeded')
        mj.mj_forward(m,d)
        if np.max(abs(read_q(m,d)-STOW))>.001:
            raise ValueError('Start at surveyed stow')
        self.stats=dict(steps=0,peak_speed_m_s=0.,peak_accel_m_s2=0.,peak_yaw_rad_s=0.,
                        peak_yaw_accel_rad_s2=0.,peak_joint_rad_s=0.,peak_joint_rad_s2=0.,
                        peak_wheel_rad_s2=0.,peak_torque_Nm=[0.]*6,settled=0,
                        seed=int(seed),encoder_stress_rad=Q_STRESS,
                        note='Nominal URDF controller, joint sensitivity from repeatability, no unit calibration')
        self.guard=Guard(m,d,self.stats)
        self.envelope=dict(radius_m=self.guard.radius,height_m=self.guard.height)
        self.events=self.guard.events
        self.reason='Contact at launch' if self.events else ''
        self.trace=[]
        self.elapsed=0
        self.reference=np.zeros(3)
        rng=np.random.default_rng(seed)
        self.bias=rng.normal(0.,Q_STRESS,6)
        self.rng=rng
        self.scale=1+rng.normal(0.,CONFIG['test_only']['encoder_scale_sigma'],4)
        self.delta=np.zeros(3)
        self.mass=np.zeros((m.nv,m.nv))
        self.q=STOW.copy()
        self.last_wheel=d.sensordata[:4].copy() if self.driven else np.zeros(4)
        self._log('stow')

    def _encoder(self):
        return self.d.sensordata[-12::2]+self.bias

    @property
    def stationary(self):
        return (not self.reason and np.max(abs(self.d.qvel))<1.e-4 and
                np.max(abs(self._encoder()-self.q))<5.e-4 and
                np.max(abs(self.reference))<1.e-7)

    def _log(self,mode):
        d=self.d
        b=d.body(BASE)
        self.trace.append(dict(time=float(d.time),xy=b.xpos[:2].tolist(),
                         yaw=float(np.arctan2(b.xmat[3],b.xmat[0])),
                         wheels=d.qpos[self.nbase-4:self.nbase].tolist(),
                         q=read_q(self.m,d).tolist(),encoders=self._encoder().tolist(),mode=mode))

    def _result(self,reason=''):
        reject=reason or self.reason
        out=dict(status='HOLD' if reject else 'OK',reason=reject,t=float(self.d.time),
                 delta=self.delta.tolist(),q=self._encoder().tolist(),stationary=bool(self.stationary))
        self.delta[:]=0.
        return out

    def _update(self):
        if not self.driven:
            return
        observed=self.d.sensordata[:4].copy()
        delta=odometry((observed-self.last_wheel)*self.scale)
        self.last_wheel=observed
        c,s=math.cos(self.delta[2]),math.sin(self.delta[2])
        self.delta += [c*delta[0]-s*delta[1],s*delta[0]+c*delta[1],delta[2]]

    def _step(self,q,v,a,mode,base_acc=None):
        if self.reason:
            return False
        d,m=self.d,self.m
        t0=float(d.time)
        old=d.qvel.copy()
        # Computed-torque servo. Dynamics stay inside the simulator. Position
        # feedback is from the joint encoders, never aircraft/room coordinates.
        acc=np.zeros(m.nv)
        err=q-self._encoder()
        acc[-6:]=np.clip(a+2*12*(v-d.sensordata[-11::2])+12**2*err,-MOVEJ_A,MOVEJ_A)
        if self.driven:
            acc[:3]=0. if base_acc is None else base_acc
        mj.mj_fullM(m,d,self.mass)
        force=self.mass@acc+d.qfrc_bias
        d.ctrl[-6:]=force[-6:]
        if self.driven:
            # Velocity actuators at the base receive reaction feedforward.
            d.ctrl[:3]=self.reference+force[:3]/m.actuator_gainprm[:3,0]
        if np.any(abs(force[-6:])>m.actuator_ctrlrange[-6:,1]+1e-9):
            self.reason='Required joint torque exceeds vendor limit'
            return False
        mj.mj_step(m,d)
        mj.mj_forward(m,d)
        try:
            found=self.guard.check(d,t0)
        except (ValueError,RuntimeError,MemoryError,FloatingPointError) as exc:
            found=[_record((BASE,'environment'),t0,d.time,d.body(BASE).xpos,
                           'Unresolved interval '+str(exc))]
            self.events.extend(found)
        if found:
            self.reason=found[0]['kind']
        self.elapsed+=1
        if self.elapsed%round(TICK/DT)==0 or self.reason:
            self._log(mode)
        stat=self.stats
        stat['steps']+=1
        def peak(key,val):
            stat[key]=max(stat[key],float(val))
        accel=(d.qvel-old)/DT
        peak('peak_joint_rad_s',max(abs(d.qvel[-6:])))
        peak('peak_joint_rad_s2',max(abs(accel[-6:])))
        stat['peak_torque_Nm']=np.maximum(stat['peak_torque_Nm'],abs(d.actuator_force[-6:])).tolist()
        if self.driven:
            peak('peak_speed_m_s',math.hypot(*d.qvel[:2]))
            peak('peak_accel_m_s2',math.hypot(*accel[:2]))
            peak('peak_yaw_rad_s',abs(d.qvel[2]))
            peak('peak_yaw_accel_rad_s2',abs(accel[2]))
            peak('peak_wheel_rad_s2',max(abs(accel[3:7])))
            if (stat['peak_speed_m_s']>SPEED+1e-6 or stat['peak_accel_m_s2']>ACCEL+1e-6 or
                stat['peak_yaw_rad_s']>TURN+1e-6 or stat['peak_yaw_accel_rad_s2']>YAW_ACCEL+1e-6 or
                stat['peak_wheel_rad_s2']>10.00001):
                self.reason=self.reason or 'Exceeded base operating envelope'
        if (np.any(abs(d.qpos[-6:])>LIMIT+1e-7) or stat['peak_joint_rad_s']>MOVEJ_V+1e-6 or
            stat['peak_joint_rad_s2']>MOVEJ_A+1e-6):
            self.reason=self.reason or 'Exceeded joint operating envelope'
        return not self.reason

    def travel(self,command,estimated_yaw):
        if not self.driven or not np.allclose(self.q,STOW,atol=.0005):
            return self._result('Base travel requires stow and enabled drive')
        target=np.asarray(command,float).copy()
        if target.shape!=(3,) or not np.isfinite(target).all() or not math.isfinite(estimated_yaw):
            raise ValueError('Invalid estimated planar command')
        speed=math.hypot(*target[:2])
        if speed>.95*SPEED:
            target[:2]*=.95*SPEED/speed
        target[2]=np.clip(target[2],-.95*TURN,.95*TURN)
        c,s=math.cos(estimated_yaw),math.sin(estimated_yaw)
        z=np.zeros(6)
        for _ in range(round(TICK/DT)):
            if self.reason: break
            change=target-self.reference
            length=math.hypot(*change[:2])
            limit=.92*ACCEL*DT
            if length>limit:
                change[:2]*=limit/length
            change[2]=np.clip(change[2],-.92*YAW_ACCEL*DT,.92*YAW_ACCEL*DT)
            self.reference+=change
            x,y,w=self.reference
            self.d.ctrl[3:7]=wheel_rates(c*x+s*y,c*y-s*x,w)
            if not self._step(STOW,z,z,'drive',change/DT): break
        self._update()
        return self._result()

    def hold(self,seconds):
        if not math.isfinite(seconds) or seconds<0:
            raise ValueError('Invalid hold duration')
        if self.reference.any():
            return self._result('Request zero base speed first')
        z=np.zeros(6)
        if self.driven:
            self.d.ctrl[3:7]=0.
        for _ in range(math.ceil(seconds/DT)):
            if not self._step(self.q,z,z,'hold'): break
        self._update()
        if self.trace[-1]['time']<self.d.time-1.e-9:
            self._log('hold')
        return self._result()

    def execute(self,path):
        if path.get('status')!='OK':
            return self._result(path.get('reason') or 'Path rejected')
        if not self.stationary:
            return self._result('Arm motion requires stopped base and settled joints')
        rows=path['samples']
        times=np.array([s['t'] for s in rows])
        values=np.array([[s[k] for k in ('q','qd','qdd')] for s in rows])
        if (len(times)<2 or times[0]!=0 or not np.all(np.diff(times)>0) or
            not np.isfinite(values).all() or not np.isfinite(times).all() or
            np.max(abs(values[0,0]-self._encoder()))>.001 or
            np.any(abs(values[:,0])>LIMIT+1.e-9) or
            np.max(abs(values[:,1]))>MOVEJ_V or np.max(abs(values[:,2]))>MOVEJ_A):
            return self._result('Invalid or stale joint path')
        poly=BPoly.from_derivatives(times,values)
        sample=np.arange(0,times[-1]-1.e-10,DT)
        q,qd,qdd=[poly(sample,nu=k) for k in range(3)]
        for pos,vel,acc in zip(q,qd,qdd):
            if not self._step(pos,vel,acc,'arm'):
                self._update()
                return self._result()
        self.q=values[-1,0].copy()
        held=self.hold(1.)
        self.delta[:]=held['delta']
        if not held['stationary']:
            self.reason=self.reason or 'Failed to settle after 1 s'
        if not self.reason:
            self.stats['settled']+=1
        return self._result()
