"""RB-KAIROS+ UR12e. SI. Only planner-owned models are accessed by Robot.
Physical state from a scene must never be passed to Robot or a scanner fit.
"""
from pathlib import Path
import math
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from .mobile_rig import BASE, add_robot, DT, _v, _section
from .mobile_profiles import SAFETY

ASSETS = Path(__file__).with_name('r08_ur12e')
JOINTS = tuple('r08_'+s+'_joint' for s in
               ('shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3'))
STOW = np.deg2rad([0.,-106.,145.,-129.,-90.,0.])
HARD_LIMIT = np.deg2rad([360.,360.,160.,360.,360.,360.])
# OA111 strain relief enters wrist 2 at extreme roll. Leave one degree of
# control headroom inside the continuously certified +/- 90 degree sweep.
LIMIT = np.deg2rad([360.,360.,160.,360.,360.,89.])
SPEED = np.deg2rad([120.,120.,180.,180.,180.,180.])
# URScript PolyScope 5.26 movej defaults. Operational commands, not absolute ratings.
MOVEJ_V, MOVEJ_A = 1.05,1.4
TOOL = 'r08_tool0'
OPTICAL = 'mr130_optical'
DECK_Z = .56162
REACH = 1.30
MASS_CAP = 12.5

def _vec(s):
    return np.fromstring(s,dtype=float,sep=' ')

def _placement(origin):
    p = _vec(origin.get('xyz'))
    r = Rotation.from_euler('xyz',_vec(origin.get('rpy')))
    return dict(pos=_v(p),quat=_v(np.roll(r.as_quat(),1)))

def _matrix(p,r):
    t=np.eye(4)
    t[:3,:3]=np.reshape(r,(3,3))
    t[:3,3]=p
    return t

def _T(v):
    a=np.asarray(v,float)
    if (a.shape!=(4,4) or not np.isfinite(a).all() or not np.allclose(a[3],[0,0,0,1])
        or not np.allclose(a[:3,:3].T@a[:3,:3],np.eye(3),atol=1e-6)
        or np.linalg.det(a[:3,:3])<=0):
        raise ValueError('Expected a rigid right-handed transform')
    return a.copy()

def _pose(estimated):
    x,y,h=np.asarray(estimated,float)
    if not np.isfinite([x,y,h]).all():
        raise ValueError('Nonfinite measured base estimate')
    return _matrix([x,y,0],Rotation.from_rotvec([0.,0.,h]).as_matrix())

def _angles(q):
    q=np.asarray(q,float)
    if q.shape!=(6,) or not np.isfinite(q).all() or (abs(q)>LIMIT+1e-10).any():
        raise ValueError('UR12e joint limit')
    return q

def add_arm(root,*,tool=None):
    """Attach after add_robot, before compilation. All assets are absolute paths."""
    rig = ET.parse(ASSETS/'ur12e.urdf')
    base=root.find(f'.//body[@name="{BASE}"]')
    if base is None or root.find(f'.//body[@name="{TOOL}"]') is not None:
        raise ValueError('Expected a single unarmed Robotnik base')
    # Robotnik Plus Xacro uses a D435. Retain the drive's torque caps but
    # discard the prior Safety-only D435f optical overlay in this profile.
    nir=base.find('geom[@name="mobile_rgbd_nir"]')
    if nir is not None:
        base.remove(nir)
        asset=root.find('asset')
        asset.remove(asset.find('mesh[@name="mobile_rgbd_nir"]'))
    compiler=_section(root,'compiler')
    compiler.set('fusestatic','false')
    _section(root,'option').set('integrator','implicitfast')
    assets=_section(root,'asset')
    bodies={'world':base}
    actuator=_section(root,'actuator')
    sensors=_section(root,'sensor')
    for j in rig.findall('joint'):
        link=j.find('child').get('link')
        parent=bodies[j.find('parent').get('link')]
        at=_placement(j.find('origin'))
        if parent is base:
            at['pos']=_v([0.,0.,DECK_Z])
        b=bodies[link]=ET.SubElement(parent,'body',name='r08_'+link,**at)
        if j.get('type')=='revolute':
            name='r08_'+j.get('name')
            idx=JOINTS.index(name)
            lim=j.find('limit')
            torque=float(lim.get('effort'))
            assert SPEED[idx]<=float(lim.get('velocity'))+1.e-8
            # MuJoCo host scenes can use degree or radian input conventions.
            cap=HARD_LIMIT[idx] if compiler.get('angle')=='radian' else np.rad2deg(HARD_LIMIT[idx])
            ET.SubElement(b,'joint',name=name,type='hinge',axis=j.find('axis').get('xyz'),
                          limited='true',range=_v([-cap,cap]))
            ET.SubElement(actuator,'motor',name=name,joint=name,ctrllimited='true',
                          ctrlrange=_v([-torque,torque]))
            for obs in ('jointpos','jointvel'):
                ET.SubElement(sensors,obs,name=name+'_'+obs,joint=name)
        link_node=rig.find(f'link[@name="{link}"]')
        inertial=link_node.find('inertial')
        if inertial is not None:
            attrs=inertial.find('inertia').attrib
            ixx,iyy,izz,ixy,ixz,iyz=map(float,(attrs['i'+k] for k in ('xx','yy','zz','xy','xz','yz')))
            matrix=np.array([[ixx,ixy,ixz],[ixy,iyy,iyz],[ixz,iyz,izz]])
            origin=inertial.find('origin')
            rot=Rotation.from_euler('xyz',_vec(origin.get('rpy'))).as_matrix()
            m=rot@matrix@rot.T
            ET.SubElement(b,'inertial',pos=origin.get('xyz'),mass=inertial.find('mass').get('value'),
                          fullinertia=_v([*np.diag(m),m[0,1],m[0,2],m[1,2]]))
        for kind in ('collision','visual'):
            col=kind=='collision'
            for spec in link_node.findall(kind):
                mesh=ASSETS/spec.find('geometry/mesh').get('filename')
                key='r08_'+('col_' if col else 'vis_')+mesh.stem
                ET.SubElement(assets,'mesh',file=mesh.resolve().as_posix(),name=key,inertia='shell')
                ET.SubElement(b,'geom',name=key,type='mesh',mesh=key,group='5' if col else '3',
                              contype='8' if col else '0',conaffinity='11' if col else '0',mass='0',
                              rgba='0 0 0 0' if col else spec.find('material/color').get('rgba'),
                              **_placement(spec.find('origin')))
    # UR MoveIt SRDF designates this adjacent pair. A stationary base is
    # world-welded, so MuJoCo's moving-parent exclusion alone is insufficient.
    ET.SubElement(_section(root,'contact'),'exclude',body1='r08_base_link_inertia',
                  body2='r08_shoulder_link')
    if tool is not None:
        tool(root,bodies['tool0'])
        for g in bodies['tool0'].iter('geom'):
            g.set('contype','8')
            g.set('conaffinity','11')
    return bodies['tool0']

def set_q(model,data,q):
    for joint,value in zip(JOINTS,_angles(q)):
        data.joint(joint).qpos[0]=value

def read_q(model,data):
    return np.array([data.joint(j).qpos[0] for j in JOINTS])

def build(*,tool=None,driven=False):
    root=ET.fromstring('<mujoco><compiler angle="radian" fusestatic="false"/><asset/><worldbody/></mujoco>')
    _section(root,'option').set('timestep',str(DT))
    add_robot(root,[0.,0.],driven=driven,mobile_profile=SAFETY)
    add_arm(root,tool=tool)
    m=mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    d=mj.MjData(m)
    set_q(m,d,STOW)
    mj.mj_forward(m,d)
    if m.body_subtreemass[m.body(TOOL).id]>MASS_CAP:
        raise ValueError('UR12e wrist payload exceeds 12.5 kg')
    return m,d

# Published ISO 9283 repeatability scaled to a lever arm for a registration
# sensitivity experiment. This is not an encoder accuracy specification.
Q_STRESS = .00005 / REACH
REST_CLEARANCE = .05  # internal operating margin to measured returns

def _local(m,i):
    mesh = m.geom_dataid[i]
    start=m.mesh_vertadr[mesh]
    return m.mesh_vert[start:start+m.mesh_vertnum[mesh]].astype(float)

def _relevant(m):
    return [i for i in range(m.ngeom)
            if m.geom(i).name.startswith('r08_') and not m.geom(i).name.startswith('r08_vis_')]

def _obb(m,d,idx):
    axes=d.geom_xmat[idx].reshape(-1,3,3)
    bounds=m.geom_aabb[idx]
    return d.geom_xpos[idx]+np.einsum('ijk,ik->ij',axes,bounds[:,:3]),axes,bounds[:,3:]

def _blocked(m,d,ids,tree=None,pad=0.):
    if d.ncon:
        return 'contact: '+', '.join(m.geom(int(x)).name for x in d.contact.geom[0])
    centers,axes,half=_obb(m,d,ids)
    if np.any(centers[:,2]-np.sum(abs(axes[:,2,:])*half,axis=1)<=pad):
        return 'floor clearance'
    if tree is not None:
        radii=np.linalg.norm(half,axis=1)+pad
        for i,neighbors in enumerate(tree.query_ball_point(centers,radii)):
            if len(neighbors):
                p=(tree.data[neighbors]-centers[i])@axes[i]
                if np.any(np.linalg.norm(np.maximum(abs(p)-half[i],0),axis=1)<=pad):
                    return 'measured clearance: '+m.geom(ids[i]).name
    return ''

def _points(measured_xyz,estimated_pose):
    if isinstance(measured_xyz,cKDTree):
        cloud=measured_xyz
    else:
        a=np.asarray(measured_xyz,float)
        if a.ndim!=2 or a.shape[1]!=3 or not np.isfinite(a).all() or not len(a):
            raise ValueError('Require measured Nx3 points in world coordinates')
        cloud=cKDTree(a)
    if not cloud.n or cloud.m!=3:
        raise ValueError('Empty or invalid measured evidence')
    t=_pose(estimated_pose)
    # Reach plus mounting height plus wrist envelope. No planning access to scene meshes.
    subset=cloud.query_ball_point(t[:3,3],4.)
    return cKDTree((cloud.data[subset]-t[:3,3])@t[:3,:3])

class Robot:
    """Planner owns only the product model, measured returns and supplied estimates."""
    def __init__(self,*,tool=None,tool_T_optical=None):
        if tool_T_optical is not None and tool is None:
            raise ValueError('Cannot plan a camera without the physical wrist')
        self.model,self.data=build(tool=tool)
        self.optical=None if tool_T_optical is None else _T(tool_T_optical)
        if self.optical is not None and mj.mj_name2id(self.model,mj.mjtObj.mjOBJ_SITE,OPTICAL)<0:
            raise ValueError('Missing MR130 optical site')
        self.ids=_relevant(self.model)
        self.indices=np.array([self.model.joint(j).qposadr[0] for j in JOINTS])
        self.tool=self.data.body(TOOL)
        self.payload_kg=float(self.model.body_subtreemass[self.model.body(TOOL).id])
        if tool is not None and not (1.17-1e-6<=self.payload_kg<=MASS_CAP):
            raise ValueError('Wrist mass must include OA111 and MR130')
        self.stow_issue=_blocked(self.model,self.data,self.ids)
        if self.stow_issue:
            raise ValueError('Stow '+self.stow_issue)

    def _local_fk(self,q,optical):
        self.data.qpos[self.indices]=q
        mj.mj_kinematics(self.model,self.data)
        tcp=_matrix(self.tool.xpos,self.tool.xmat)
        if optical:
            if self.optical is None:
                raise ValueError('No supported tool-to-optical calibration')
            return tcp@self.optical
        return tcp

    def fk(self,q,estimated_pose,*,optical=False):
        return _pose(estimated_pose)@self._local_fk(_angles(q),optical)

    def uncertainty(self,q,sigma_xy_m,sigma_yaw_rad):
        sigmas=np.array([sigma_xy_m,sigma_yaw_rad])
        if not np.isfinite(sigmas).all() or np.min(sigmas)<=0:
            raise ValueError('Positive base priors required')
        q=_angles(q)
        t=self._local_fk(q,True)
        cols=[]
        for dq in np.eye(6)*Q_STRESS:
            p=self._local_fk(q+dq,True)
            cols.append(np.r_[p[:3,3]-t[:3,3],
                Rotation.from_matrix(p[:3,:3]@t[:3,:3].T).as_rotvec()])
        a=np.asarray(cols)
        return (float(math.hypot(sigma_xy_m,sigma_yaw_rad*np.linalg.norm(t[:2,3]),
                                 np.linalg.norm(a[:,:3]))),
                float(math.hypot(sigma_yaw_rad,np.linalg.norm(a[:,3:]))))

    def _eligible(self,q):
        self.data.qpos[self.indices]=q
        mj.mj_forward(self.model,self.data)
        p=self.tool.xpos
        return (max(np.linalg.norm(p-self.data.body(n).xpos) for n in
                    ('r08_base_link','r08_shoulder_link'))<=REACH and
                not _blocked(self.model,self.data,self.ids))

    def ik(self,target_T,estimated_pose,seed=None,*,optical=False):
        desired=np.linalg.inv(_pose(estimated_pose))@_T(target_T)
        def error(q):
            t=self._local_fk(q,optical)
            return np.r_[t[:3,3]-desired[:3,3],
                Rotation.from_matrix(t[:3,:3]@desired[:3,:3].T).as_rotvec()]
        for start in (STOW if seed is None else _angles(seed),STOW*np.array([1,1,-1,1,1,1])):
            sol=least_squares(error,start,bounds=(-LIMIT,LIMIT),max_nfev=80)
            if np.max(abs(sol.fun))<1.e-5 and self._eligible(sol.x):
                return sol.x
        return None

    def aim(self,aim_xyz,estimated_pose,seed=None,*,optical=True):
        """Choose candidate joints from a measured world target, no scene visibility query."""
        T=_pose(estimated_pose)
        p=np.asarray(aim_xyz,float)
        if p.shape!=(3,) or not np.isfinite(p).all():
            raise ValueError('Finite measured xyz required')
        target=T[:3,:3].T@(p-T[:3,3])
        current=STOW if seed is None else _angles(seed)
        yaw=math.atan2(target[1],target[0])
        solutions=[]
        # Solve over both joint vector and range. Penalize motion and departure from focus.
        def residual(x):
            t=self._local_fk(x[:6],optical)
            return np.r_[t[:3,3]+t[:3,2]*x[6]-target,.032*(x[6]-1.30),
                         .003*(x[:6]-current)]
        for init in [current]+[np.r_[yaw,np.deg2rad(rest)] for rest in
                [(-105,145,-40,-90,0),(-65,105,-80,90,0),
                 (-95,110,20,-90,75),(-120,125,-25,90,-75),(-60,-80,95,-90,0)]]:
            sol=least_squares(residual,np.r_[init,1.30],max_nfev=65,
                              bounds=(np.r_[-LIMIT,.8],np.r_[LIMIT,2.7]))
            q=sol.x[:6]
            if np.linalg.norm(sol.fun[:3])>.015 or not self._eligible(q):
                continue
            if any(np.linalg.norm(q-old)<.05 for _,old in solutions):
                continue
            solutions.append((float(np.linalg.norm(sol.fun)),q.copy()))
        return [q for _,q in sorted(solutions,key=lambda item:item[0])]

    def trajectory(self,start_q,goal_q,estimated_pose,measured_xyz,*,dt=.02):
        """Stopped-base quintic segment. Check against measured obstacles and own links."""
        from scipy.interpolate import BPoly
        q0,q1=map(_angles,(start_q,goal_q))
        if not .001<=dt<=.05:
            raise ValueError('Unsupported path sample time')
        def hold(reason):
            return dict(status='HOLD',reason=reason,duration_s=0.,samples=[])
        if not self._eligible(q1):
            return hold('Goal outside supported wrist reach or a contact')
        tree=_points(measured_xyz,estimated_pose)
        diff=np.max(abs(q1-q0))
        # Exact extrema of a rest-to-rest quintic, plus motor tracking headroom.
        duration=math.ceil(max(.2,1.875*diff/(.75*MOVEJ_V),
                            math.sqrt((10/math.sqrt(3))*diff/(.75*MOVEJ_A)))/dt)*dt
        zeros=np.zeros(6)
        poly=BPoly.from_derivatives([0.,duration],[[q0,zeros,zeros],[q1,zeros,zeros]])
        times=np.linspace(0.,duration,round(duration/dt)+1)
        q,qd,qdd=[poly(times,nu=i) for i in range(3)]
        # Sum-of-link-lengths bound for any arm material point including the wrist.
        # Margin covers intermediate motion since each component is monotonic.
        slack=2.5*np.max(np.sum(abs(np.diff(q,axis=0)),axis=1))*.5
        samples=[]
        for t,angles,rates,acc in zip(times,q,qd,qdd):
            self.data.qpos[self.indices]=angles
            mj.mj_forward(self.model,self.data)
            why=_blocked(self.model,self.data,self.ids,tree,REST_CLEARANCE+slack)
            if why:
                return hold(why)
            samples.append(dict(t=float(t),q=angles.tolist(),qd=rates.tolist(),qdd=acc.tolist()))
        return dict(status='OK',reason='Measured clearance screen, execution guard required',
                    duration_s=float(duration),samples=samples)

