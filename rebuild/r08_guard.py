"""Physical safety monitor. Events are for the replay log, never for planning.

Coordinate interpolation is only between adjacent integrated MuJoCo states.
Only swept motion over measured *time* is certified here, never hardware.
"""
import igl
import mujoco as mj
import numpy as np

from .engine_scene import world_mesh
from .engine_contacts import intersection
from .mobile_rig import BASE, WHEELS, RADIUS, CONFIG
from .mobile_sweep import _first_blocked, FLOOR_TOL
from .r08_robot import JOINTS, _relevant, _obb

def _record(names,t0,t1,xyz,kind,confirmed=False,t=None):
    return dict(time=float(t if t is not None else t0),step_s=[float(t0),float(t1)],
                parts=list(names),xyz=np.asarray(xyz).tolist(),kind=kind,confirmed=bool(confirmed))

def wrist_clearance(m,d):
    """Prove separation from wrist 2 for the otherwise adjacent mounted tool.

    In the wrist frame at roll zero, clip conservatively by whole triangles
    spanning the common Z slab. The tool rotates about +Z. A separating normal
    (0,1,0) rotates with it. The support-function Lipschitz bound accounts for
    the whole interval between each pair of angular samples.
    """
    if mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,'r08_oa111')<0:
        return dict(fitted=False)
    t=d.body('r08_tool0')
    origin,rotation=t.xpos,t.xmat.reshape(3,3)
    if (abs(d.joint(JOINTS[-1]).qpos[0])>1.e-9 or
        np.linalg.norm(origin-d.xanchor[m.joint(JOINTS[-1]).id])>1.e-7 or
        abs(rotation[:,2]@d.xaxis[m.joint(JOINTS[-1]).id])<.999999):
        raise ValueError('Expected zero roll and coaxial tool0')
    def mesh(name):
        v,f=world_mesh(m,d,m.geom(name).id)
        return (v-origin)@rotation,f
    adapter=mesh('r08_oa111')
    head=mesh('r08_mr130')
    q=np.deg2rad(np.arange(-90.,91.))
    norms=np.stack((-np.sin(q),np.cos(q)))
    results={}
    for key in [m.geom(i).name for i in range(m.ngeom) if 'wrist2' in m.geom(i).name]:
        w,g=mesh(key)
        for tag,(v,f) in (('mr130',head),('oa111',adapter)):
            lower=v[:,2].min()
            upper=w[:,2].max()
            gap=lower-upper
            if gap<=0:
                a=np.unique(f[v[f,2].min(1)<=upper])
                b=np.unique(g[w[g,2].max(1)>=lower])
                points=w[b,:2]
                allowance=np.linalg.norm(points,axis=1).max()*np.deg2rad(.5)
                gap=(points@norms).min()-v[a,1].max()-allowance
            if not np.isfinite(gap) or gap<=0:
                raise ValueError('Unresolved wrist sweep '+tag+'/'+key)
            results[tag+'/'+key]=float(gap)
    # Fixed couplings share a rigid transform and cannot be tested as moving
    # pairs. Expose actual CAD contacts and the tool-frame witness separately.
    seating=[]
    for name,other in [('r08_mr130',head),('r08_col_wrist3',mesh('r08_col_wrist3')),
                       ('r08_vis_wrist3_vis0',mesh('r08_vis_wrist3_vis0'))]:
        hit=intersection(adapter,other,inside=(False,False))
        if hit is not None:
            seating.append(dict(parts=['r08_oa111',name],tool_xyz=hit[0].tolist(),kind=hit[1],
                                fixed=True,physical_fit_verified=False))
    return dict(fitted=True,min_clearance_m=min(results.values()),bounds_m=results,
                verified_roll_deg=[-90.,90.],operating_roll_deg=[-89.,89.],
                fixed_mesh_contacts=seating)

class Guard:
    """Swept robot vs world, plus internal MuJoCo convex distance checks."""
    def __init__(self,m,d,stats):
        self.m=m
        self.tmp=mj.MjData(m)
        self.stats=stats
        self.fixed=[]
        self.parts=[]
        self.arm=_relevant(m)
        self.radius=np.hypot(*CONFIG['dimensions_m'][:2])*.5
        self.height=CONFIG['dimensions_m'][2]
        self.arm_q=np.array([m.joint(j).qposadr[0] for j in JOINTS])
        self.xyz0=d.body(BASE).xpos.copy()
        self.wheels={m.body('mobile_'+w).id:m.joint('mobile_'+w+'_wheel').qposadr[0] for w in WHEELS}
        self.yaw=m.joint('mobile_yaw').qposadr[0] if m.nv==13 else None
        self.environment=[]
        self.events=[]
        stats['wrist']=wrist_clearance(m,d)
        for i in range(m.ngeom):
            name=m.geom(i).name
            if name.startswith(('hangar_wall_','r08_vis_')) or name=='hangar_stairs':
                continue
            if m.geom_type[i]!=mj.mjtGeom.mjGEOM_MESH:
                raise ValueError('Unsupported R08 shape '+name)
            v,f=world_mesh(m,d,i)
            body=m.geom_bodyid[i]
            if name.startswith(('mobile_','r08_')):
                local=(v-d.xpos[body])@d.xmat[body].reshape(3,3)
                if body in self.wheels:
                    if (abs(d.xpos[body,2]-RADIUS)>FLOOR_TOL or
                        np.linalg.norm(local[:,[0,2]],axis=1).max()>RADIUS+FLOOR_TOL):
                        raise ValueError('Wheel seating unresolved')
                elif np.min(v[:,2])<=FLOOR_TOL:
                    raise ValueError('Initial floor violation '+name)
                self.parts.append((i,name,body,local,f))
                self.height=max(self.height,float(v[:,2].max()))
                self.radius=max(self.radius,float(np.linalg.norm(v[:,:2]-self.xyz0[:2],axis=1).max()))
                continue
            if m.body_weldid[body]!=0:
                raise ValueError('Unhandled moving body '+name)
            if name=='hangar':
                floor=(abs(v[f,2])<=FLOOR_TOL).all(1)
                if not floor.any():
                    raise ValueError('Missing floor')
                f=f[~floor]
            if not len(f):
                continue
            tree=igl.AABB()
            tree.init(v,f)
            self.fixed.append((name,v,f,tree,v.min(0),v.max(0)))
        # Query only actual robot meshes. The base and wheel chain was already
        # seated, so internally compare all independent arm joins with the others.
        self.index=np.array([i for i,*_ in self.parts])
        self.radii=m.geom_rbound[self.index]
        self.pairs=[]
        for i in self.arm:
            bi=m.body_weldid[m.geom_bodyid[i]]
            for j in self.index:
                bj=m.body_weldid[m.geom_bodyid[j]]
                if (j in self.arm and j>=i) or bi==bj:
                    continue
                if m.body_weldid[m.body_parentid[bi]]==bj or m.body_weldid[m.body_parentid[bj]]==bi:
                    # For moving parent-child pairs MuJoCo filters adjacent links.
                    # The shoulder's parent is the base, exclude only its actual
                    # adjoining base mount, still check chassis, sensors and wheels.
                    if j in self.arm or m.geom(i).name=='r08_col_base':
                        continue
                self.pairs.append((int(i),int(j)))
        self.pairs=np.asarray(self.pairs,int)
        # Bound relative travel, cancelling rotations shared by both links.
        # Each revolute lever is bounded by the sum of downstream link lengths.
        weights=np.zeros((m.ngeom,m.nq))
        for i in self.index:
            reach=np.linalg.norm(m.geom_pos[i])+m.geom_rbound[i]
            child=int(m.geom_bodyid[i])
            while child and m.body(child).name!=BASE:
                if m.body_jntnum[child]:
                    joint=m.body_jntadr[child]
                    if m.body_jntnum[child]!=1 or np.linalg.norm(m.jnt_pos[joint])>1e-8:
                        raise ValueError('Unsupported hinge placement')
                    weights[i,m.jnt_qposadr[joint]]=reach
                reach+=np.linalg.norm(m.body_pos[child])
                child=int(m.body_parentid[child])
        wi,wj=weights[self.pairs[:,0]],weights[self.pairs[:,1]]
        self.relative=(wi+wj)*((wi==0)^(wj==0))
        self.lever=max(2.5,float(weights.max()))
        self._self_margin=0.
        self._external_margin=0.
        self._pose=d.qpos.copy()
        self._arm_travel=0.
        self._external_travel=0.
        for name,v,f,tree,lo,hi in self.fixed:
            for i,part_name,body,local,ff in self.parts:
                if (np.any(d.geom_xpos[i]-m.geom_rbound[i]>hi) or
                    np.any(d.geom_xpos[i]+m.geom_rbound[i]<lo)):
                    continue
                w=world_mesh(m,d,i)
                hit=intersection(w,(v,f),inside=(False,False) if name=='hangar' else None)
                if hit is not None:
                    self.events.append(_record((part_name,name),d.time,d.time,hit[0],
                                               'initial '+hit[1],True))
        self.stats.update(ipc_queries=0,intervals=0,near_intervals=0,internal_queries=0,
                          static_meshes=len(self.fixed),moving_meshes=len(self.parts),
                          method='MuJoCo FK, convex separation and libigl AABB + IPC AdditiveCCD')
        # A concave object's MuJoCo global hull closes off valid space.
        # Once the triangle guard is live, only the triangle guard judges
        # static contacts. Sensor meshes and visibility remain unchanged.
        for i in range(m.ngeom):
            if m.body_weldid[m.geom_bodyid[i]]==0 and not m.geom(i).name.startswith(('mobile_','r08_')):
                m.geom_contype[i]=0
                m.geom_conaffinity[i]=0

    def _self(self,d,t0,t1,delta):
        # Bound each link displacement due to revolute motion by summed arc
        # lengths. 2.5 m exceeds summed UR12e link + camera lever lengths.
        movement=self.lever*np.abs(delta[self.arm_q]).sum()
        spin=max(abs(delta[i]) for i in self.wheels.values())*.20
        self._arm_travel+=2*movement+spin
        if self._arm_travel<self._self_margin:
            return []
        m=self.m
        centers,axes,half=_obb(m,d,self.arm)
        floor=centers[:,2]-np.sum(abs(axes[:,2,:])*half,axis=1)
        mindist=float(floor.min())
        if mindist<=movement+FLOOR_TOL:
            i=self.arm[int(floor.argmin())]
            verts,_=world_mesh(m,d,i)
            v=verts[np.argmin(verts[:,2])]
            if v[2]<=movement+FLOOR_TOL:
                return [_record((m.geom(i).name,'hangar_floor'),t0,t1,v,'floor sweep',v[2]<=0,t1)]
            mindist=float(v[2])
        a,b=self.pairs.T
        diff=np.linalg.norm(d.geom_xpos[a]-d.geom_xpos[b],axis=1)-m.geom_rbound[a]-m.geom_rbound[b]
        threshold=max(.08,2*movement+spin)
        margin=min(mindist,threshold)
        point=np.empty(6)
        candidates=diff<threshold
        for (i,j),travel in zip(self.pairs[candidates],self.relative[candidates]@abs(delta)):
            self.stats['internal_queries']+=1
            dist=mj.mj_geomDistance(m,d,int(i),int(j),threshold,point)
            margin=min(margin,dist)
            slack=travel
            if not np.isfinite(dist) or dist<=slack+1.e-7:
                # Hull overlap alone never counts as a confirmed mesh strike.
                hit=intersection(world_mesh(m,d,i),world_mesh(m,d,j),inside=(False,False))
                v=hit[0] if hit else (d.geom_xpos[i]+d.geom_xpos[j])*.5
                return [_record((m.geom(i).name,m.geom(j).name),t0,t1,v,
                                'internal '+hit[1] if hit else 'internal clearance unresolved',
                                hit is not None,t1)]
        self._self_margin=max(0.,margin-1.e-6)
        self._arm_travel=0.
        return []

    def check(self,d,t0):
        self.stats['intervals']+=1
        a=self._pose
        b=d.qpos
        delta=b-a
        t1=d.time
        m=self.m
        if not (t1>t0 and np.isfinite(b).all()):
            raise ValueError('Invalid interval')
        outcome=self._self(d,t0,t1,delta)
        yaw=abs(delta[self.yaw]) if self.yaw is not None else 0.
        translation=np.linalg.norm(delta[:2]) if self.yaw is not None else 0.
        angular=yaw+abs(delta[self.arm_q]).sum()
        # Bounding sphere centers translate with their links. Wheel spin is
        # covered using pivot-centered spheres and does not affect that bound.
        move=translation+self.lever*angular
        self._external_travel+=move
        if self.fixed and self._external_travel>=self._external_margin:
            centers=d.geom_xpos[self.index].copy()
            radii=self.radii.copy()
            for k,(_,_,body,_,_) in enumerate(self.parts):
                if body in self.wheels:
                    centers[k]=d.xpos[body]
                    radii[k]=.2
            margin=np.inf
            for name,v,f,tree,lo,hi in self.fixed:
                possible=np.all((centers+radii[:,None]+.25+move>=lo)&
                                (centers-radii[:,None]-.25-move<=hi),axis=1)
                if not possible.any():
                    margin=min(.25,margin)
                    continue
                idx=np.flatnonzero(possible)
                dist=np.sqrt(tree.squared_distance(v,f,centers[idx])[0])-radii[idx]
                if not np.isfinite(dist).all():
                    raise ValueError('Invalid broad phase')
                margin=min(margin,.25,float(dist.min())-1e-6)
                for k in idx[dist<=move+1e-6]:
                    self.stats['near_intervals']+=1
                    i,part,body,verts,ff=self.parts[k]
                    def pose(u):
                        self.tmp.qpos[:]=a+u*delta
                        mj.mj_kinematics(m,self.tmp)
                        return verts@self.tmp.xmat[body].reshape(3,3).T+self.tmp.xpos[body]
                    spin=abs(delta[self.wheels[body]]) if body in self.wheels else 0.
                    arc=self.lever*(angular+spin)**2/8
                    collision=_first_blocked(pose,ff,(v,f),arc,t1-t0,self.stats)
                    if collision is not None:
                        l,h,u,point,kind,yes=collision
                        event=_record((part,name),t0,t1,point,kind,yes,t0+u*(t1-t0))
                        event['interval_s']=[t0+l*(t1-t0),t0+h*(t1-t0)]
                        outcome.append(event)
            self._external_travel=0.
            self._external_margin=max(0.,margin)
        self._pose=b.copy()
        self.events.extend(outcome)
        return outcome
