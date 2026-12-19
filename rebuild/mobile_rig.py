"""RB-KAIROS vendor mesh rig. Only MuJoCo handles motion, rays and contacts."""
from pathlib import Path
import json
import math
import xml.etree.ElementTree as ET

import numpy as np
from .mobile_profiles import REFERENCE, SAFETY, WHEEL_ACCEL, filter_mesh

ASSETS = Path(__file__).with_name("mobile_assets")
BASE = "mobile_kairos"
WHEELS = ("front_right", "front_left", "back_left", "back_right")
RADIUS, RX, RY = .127, .21528, .259
CONFIG = json.loads(Path(__file__).with_name("mobile_config.json").read_text(encoding="utf8"))
TEST = CONFIG["test_only"]
SPEED = min(TEST["speed_m_s"], CONFIG["speed_max_m_s"])
ACCEL, TURN, DT = TEST["acceleration_m_s2"], TEST["yaw_rate_rad_s"], TEST["dt_s"]
CAMERA = (.3685, .020, .37762)  # optical frame, case visual shifted +14.9 mm
LASERS = ((.2865, -.20894, .3083, -45.), (-.2865, .20894, .3083, 135.))


def _v(a):
    return " ".join(map(str, a))


def _section(root, name):
    element = root.find(name)
    return element if element is not None else ET.SubElement(root, name)


def add_robot(root, xy, yaw=0.0, *, driven=False, mobile_profile=REFERENCE):
    """Attach to a MuJoCo XML Element. Unique names, SI units, absolute mesh paths."""
    asset = _section(root, "asset")
    if mobile_profile not in (REFERENCE, SAFETY):
        raise ValueError('Unknown mobile_profile')
    world = _section(root, "worldbody")
    c, s = math.cos(yaw), math.sin(yaw)
    body = ET.SubElement(world, 'body', name=BASE, pos=_v((*xy, RADIUS)),
                         quat=_v((math.cos(yaw/2),0,0,math.sin(yaw/2))))
    # Total mass uses the current 115 kg catalog. Source body inertia and
    # individual wheel masses are model estimates (see mobile_notes.md).
    ET.SubElement(body, "inertial", pos="0 0 0", mass="89", diaginertia="1.391 6.853 6.125")
    if driven:
        actuators = _section(root, "actuator")
        sensors = _section(root, "sensor")
        for name, axis in (("x",(c,-s,0)), ("y",(s,c,0)), ("yaw",(0,0,1))):
            j = "mobile_"+name
            turning = name == "yaw"
            ET.SubElement(body, "joint", name=j, type="hinge" if turning else "slide",
                          axis=_v(axis), limited="false")
            ET.SubElement(actuators, "velocity", name=j, joint=j,
                          kv="300" if turning else "2800", forcelimited="true",
                          forcerange="-6 6" if turning else "-40 40")
    loaded = set()

    def part(parent, name, mesh, color, xyz=(0,0,0), quat=(1,0,0,0), contact=True):
        if mesh in ("rbkairos_chassis", "intel_d435"):
            for i in ("0","1"):
                part(parent, name+i, mesh+i, color, xyz, quat, contact)
            return
        if mesh not in loaded:
            ET.SubElement(asset, "mesh", name="mobile_"+mesh,
                          file=(ASSETS/(mesh+".stl")).resolve().as_posix(),
                          inertia="shell")
            loaded.add(mesh)
        ET.SubElement(parent, "geom", name="mobile_"+name, mesh="mobile_"+mesh,
                      type="mesh", pos=_v(xyz), quat=_v(quat), rgba=color,
                      group="3", contype="2" if contact else "0",
                      conaffinity="1" if contact else "0", mass="0")

    part(body, "chassis", "rbkairos_chassis", ".16 .20 .24 1")
    part(body, "top", "rbkairos_top_cover", ".49 .54 .58 1", (0,0,.56812))
    part(body, "imu", "vectornav_vn100", ".5 .1 .1 1", (.127,-.129,.212), contact=False)
    # The plain STL uses the same case axes as the source visual.
    part(body, "rgbd", "intel_d435", ".75 .78 .8 1", (.3834,.0025,.25062), (.5,.5,.5,.5))
    if mobile_profile == SAFETY:
        vertices,faces = filter_mesh()
        ET.SubElement(asset,'mesh',name='mobile_rgbd_nir',inertia='shell',
                      vertex=_v((vertices-[0.,0.,RADIUS]).ravel()),face=_v(faces.ravel()))
        loaded.add('rgbd_nir')
        part(body,'rgbd_nir','rgbd_nir','.12 .06 .11 1')
    for prefix, (x,y,z,angle) in zip(("front","rear"), LASERS):
        # Rz(angle+pi) Ry(-pi) Rx(-pi/2), expressed as quaternion wxyz.
        a = math.radians(angle+180)/2
        ca, sa = math.cos(a)/math.sqrt(2), math.sin(a)/math.sqrt(2)
        part(body, prefix+"_s300", "s300", ".92 .69 .06 1",
             (x,y,.2973), (sa,sa,-ca,-ca))
    for name, (x,y) in zip(WHEELS, ((RX,-RY),(RX,RY),(-RX,RY),(-RX,-RY))):
        wheel = ET.SubElement(body, "body", name="mobile_"+name, pos=_v((x,y,0)))
        mass = 6.5
        transverse = mass*(3*RADIUS**2+.087**2)/12
        ET.SubElement(wheel, "inertial", mass=str(mass), pos="0 0 0",
                      diaginertia=_v((transverse,mass*RADIUS**2/2,transverse)))
        joint = "mobile_"+name+"_wheel"
        ET.SubElement(wheel, "joint", name=joint, type="hinge", axis="0 1 0", limited="false")
        part(wheel, name, "kairos_mecanum_wheel_"+("1" if x*y>0 else "2"), ".23 .26 .29 1")
        if driven:
            torque = (mass*RADIUS**2/2*WHEEL_ACCEL if mobile_profile == SAFETY else 3.)
            ET.SubElement(actuators, "velocity", name=joint, joint=joint, kv="2",
                          forcelimited="true", forcerange=_v((-torque, torque)))
            ET.SubElement(sensors, "jointpos", name=joint, joint=joint)
    return body


def wheel_rates(vx, vy, omega):
    r = (RX+RY)*omega
    return np.array([vx+vy+r, vx-vy-r, vx+vy-r, vx-vy+r])/RADIUS


def odometry(delta):
    fr, fl, bl, br = np.asarray(delta)*RADIUS/4
    return np.array([fr+fl+bl+br, fr-fl+bl-br, (fr-fl-bl+br)/(RX+RY)])


def xml(root):
    return ET.tostring(root, encoding="unicode")


class SafetyRamp:
    """Shape commands between perception ticks. No state or pose feedback.

    Operates only on our stock seven-axis MuJoCo rig. No velocity reset.
    Acceleration settings are engineering limits, not motor specifications.
    """
    def __init__(self,m,d):
        import mujoco as mj
        from .mobile import KEEP
        if (m.nu!=7 or m.nv!=7 or m.opt.timestep!=DT or
                m.opt.integrator!=mj.mjtIntegrator.mjINT_IMPLICITFAST or
                m.actuator(0).name!='mobile_x' or m.actuator(2).name!='mobile_yaw'):
            raise ValueError('Unexpected Safety drive')
        mj.mj_forward(m,d)
        mass=np.empty((7,7))
        mj.mj_fullM(m,d,mass)
        if not np.allclose(mass[:3,:3],np.diag(np.diag(mass)[:3]),atol=1e-10):
            raise ValueError('Unexpected planar inertia')
        self.yaw_accel=TEST['yaw_acceleration_rad_s2']
        limits=np.array([ACCEL,ACCEL,self.yaw_accel])
        # Never raise test force or torque ceilings, including under added mass.
        original=m.actuator_forcerange[:3,1].copy()
        inertia=np.diag(mass)[:3]
        cap=np.minimum(original,inertia*limits)
        m.actuator_forcerange[:3]=np.column_stack((-cap,cap))
        # implicitfast evaluates force before damping. A rate-limited target
        # can lead the last velocity by (M/kv + dt)*a. Avoid asymmetric
        # saturation when turning by keeping that raw force within both caps.
        kv=m.actuator_gainprm[:3,0]
        effective=cap/(inertia+kv*DT)*(1.-1e-10)  # stay below clip at round-off
        self.accel=float(min(effective[:2]))
        self.yaw_accel=float(effective[2])
        self.reference=np.zeros(3)
        self.target=np.zeros(3)
        self.heading=0.
        tick=1/TEST['sense_hz']
        radius=math.hypot(*CONFIG['dimensions_m'][:2])/2
        margin=KEEP-radius-CONFIG['sensors'][1]['sigma_floor_m']
        if margin<=0:
            raise ValueError('No braking allowance after footprint')
        # Solve v²/(2a) + v*(observation period + lag) <= free margin.
        lag=float(tick+DT+max(inertia[:2]/kv[:2]))
        self.speed=min(SPEED,math.sqrt((self.accel*lag)**2+2*self.accel*margin)-self.accel*lag)
        # Hold long enough to ramp to zero and let velocity servos settle at
        # the existing arrival thresholds, then round up to a sensor tick.
        settling=np.log(np.array([self.speed/.005,self.speed/.005,TURN/.012]))*(
            inertia/kv+DT)
        self.brake_s=math.ceil(max(self.speed/self.accel+max(settling[:2]),
                                   TURN/self.yaw_accel+settling[2])/tick)*tick
        self.forward=max(1.02,KEEP)
        self.info=dict(policy='safety-ramp-v1',verified_hardware_limits=False,
                       scope='Engineering command ramp and simulated force caps only',
                       speed_m_s=self.speed,turn_rad_s=TURN,command_planar_m_s2=self.accel,
                       clearance_m=KEEP,stopping_margin_m=margin,brake_response_s=lag,
                       command_yaw_rad_s2=self.yaw_accel,brake_s=self.brake_s,
                       planar_cap_m_s2=ACCEL,yaw_cap_rad_s2=TEST['yaw_acceleration_rad_s2'],
                       guard_forward_m=self.forward,force_n_and_torque_nm=cap.tolist(),
                       commanded_every_s=DT)

    def command(self,vx,vy,yaw_rate,estimated_heading):
        speed=math.hypot(vx,vy)
        factor=self.speed/speed if speed>self.speed else 1.
        self.target[:]=(vx*factor,vy*factor,max(-TURN,min(TURN,yaw_rate)))
        self.heading=estimated_heading

    def advance(self,m,d):
        import mujoco as mj
        delta=self.target-self.reference
        mag=math.hypot(delta[0],delta[1])
        if mag>self.accel*DT:
            delta[:2]*=self.accel*DT/mag
        lim=self.yaw_accel*DT
        delta[2]=max(-lim,min(lim,delta[2]))
        self.reference+=delta
        x,y,w=self.reference
        c,s=math.cos(self.heading),math.sin(self.heading)
        d.ctrl[:3]=self.reference
        d.ctrl[3:]=wheel_rates(c*x+s*y,c*y-s*x,w)
        mj.mj_step(m,d)
