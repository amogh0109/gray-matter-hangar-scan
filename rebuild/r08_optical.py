"""Full native optical measurements. MuJoCo site and optical meshes stay inside Exposure."""
from pathlib import Path
import json
from functools import lru_cache
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.ndimage import zoom
import mujoco as mj

CONFIG=Path(__file__).with_name('r08_mr130.json')
CFG=json.loads(CONFIG.read_text(encoding='utf8'))
CAL=CONFIG.with_name(CFG['optics'])
W,H=CFG['resolution']
NEAR,FAR=CFG['range_m']
PRJ=CFG['projector']
STRESS=CFG['engineering_assumptions']


@lru_cache(maxsize=1)
def slopes():
    """Unit-Z ray mapping learned from the manufacturer's MR130 sample XYZ."""
    c=np.array(json.loads(CAL.read_text())['slope_coefficients'])
    u=(np.arange(W)+.5)/(W/2)-1
    v=(np.arange(H)+.5)/(H/2)-1
    out=np.empty((H,W,2),np.float32)
    for k in range(2):
        # Separable evaluation of the two bivariate polynomials.
        mat=np.zeros((6,6))
        for d in range(6):
            for a in range(d+1):
                mat[d-a,a]=c[d*(d+1)//2+a,k]
        out[:,:,k]=np.polynomial.polynomial.polyvander(v,5)@mat@np.polynomial.polynomial.polyvander(u,5).T
    out.flags.writeable=False
    return out.reshape(-1,2)


def local(pixel,z):
    return np.column_stack((slopes()[pixel]*z[:,None],z))


def signal(shape,seed):
    rng=np.random.default_rng(seed)
    size=STRESS['spatial_correlation_px']
    tile=rng.standard_normal(tuple(k//size for k in shape),dtype=np.float32)
    field=zoom(tile,size,order=1)
    field-=field.mean()
    field/=field.std()
    return field


def response(depth,rng,spatial,scale):
    """Convert one physical exposure to a measured axial image. No mesh IDs."""
    good=depth>0
    d=np.pad(depth,1,mode='edge')
    dx=d[1:-1,2:]-d[1:-1,:-2]
    dy=d[2:,1:-1]-d[:-2,1:-1]
    noise=CFG['noise']
    s=np.interp(depth,noise['z_m'],noise['point_sigma_mm']).astype('f4')*.001
    plane=np.interp(depth,noise['z_m'],noise['local_plane_mm']).astype('f4')*.001
    slope=np.hypot(dx,dy)*2012/np.maximum(depth,.1)
    incidence=1/np.sqrt(1+slope*slope)
    good&=incidence>=STRESS['minimum_cosine']
    good&=rng.random(depth.shape,dtype=np.float32)>(STRESS['base_dropout']+
            STRESS['grazing_dropout']*(1-incidence)**2)
    u=np.linspace(-1,1,W,dtype=np.float32)
    bias=STRESS['axial_bow_m']*(u*u-1/3)
    measured=(depth*(1+scale)+bias+(np.sqrt(np.maximum(0,plane*plane-s*s))*spatial+
              s*rng.standard_normal(depth.shape,dtype=np.float32))/np.sqrt(np.maximum(.18,incidence)))
    return np.where(good&(measured>=NEAR)&(measured<=FAR),measured,0).astype('<f4')


class Exposure:
    def __init__(self,model,data,site='mr130_optical',seed=1808,backend='mujoco'):
        self.m,self.d=model,data
        self.idx=model.site(site).id
        self.shell=model.geom('r08_mr130').id
        if model.site_bodyid[self.idx]!=model.geom_bodyid[self.shell]:
            raise ValueError('Optical site must be attached to MR130')
        if backend=='warp':
            import warnings
            warnings.warn('R08 wrist uses official mujoco.mj_multiRay. Update legacy warp request to mujoco.', RuntimeWarning)
        elif backend!='mujoco':
            raise ValueError('Only official mujoco.mj_multiRay supported')
        self.requested_backend=backend
        self.backend='mujoco'
        self.rng=np.random.default_rng(seed)
        self.scale=self.rng.normal(0,STRESS['scale_sigma'])
        self.dt=self.rng.normal(0,STRESS['mount_translation_sigma_m'],3)
        self.dr=Rotation.from_rotvec(self.rng.normal(0,STRESS['mount_rotation_sigma_rad'],3)).as_matrix()
        self.spatial=signal((H,W),seed+1)

    def _tracer(self):
        mask=np.array([1,0,0,1,0,0],np.uint8)
        def ray(origin,dirs):
            ids=np.empty(len(dirs),np.int32)
            dist=np.empty(len(dirs))
            mj.mj_multiRay(self.m,self.d,origin,np.ascontiguousarray(dirs,dtype=float).ravel(),
                           mask,True,-1,ids,dist,None,len(dirs),3.4)
            return dist
        return ray

    def full(self):
        m,d=self.m,self.d
        twist=np.empty(6)
        mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_SITE,self.idx,twist,0)
        if np.linalg.norm(twist[:3])>.001 or np.linalg.norm(twist[3:])>.001:
            raise RuntimeError('MR130 not stationary')
        R=d.site_xmat[self.idx].reshape(3,3)
        eye=d.site_xpos[self.idx]+R@self.dt
        R=R@self.dr
        source=eye+R[:,0]*PRJ['baseline_m']
        projector=Rotation.from_euler('y',-PRJ['inward_deg'],degrees=True).as_matrix()
        limits=np.tan(np.deg2rad(PRJ['fov_deg'])*.5)
        trace=self._tracer()
        result=np.zeros(H*W,np.float32)
        count=lit=0
        original=int(m.geom_group[self.shell])
        try:
            # Suppress the lens housing alone, retaining the arm and bracket.
            m.geom_group[self.shell]=5
            for i in range(0,W*H,32*W):
                uv=slopes()[i:i+32*W]
                v=np.column_stack((uv,np.ones(len(uv))))
                length=np.linalg.norm(v,axis=1)
                z=trace(eye,(v/length[:,None])@R.T)/length
                j=np.flatnonzero((z>=NEAR)&(z<=FAR))
                count+=len(j)
                if not len(j):
                    continue
                delta=v[j]*z[j,None]
                delta[:,0]-=PRJ['baseline_m']
                pv=delta@projector
                length=np.linalg.norm(delta,axis=1)
                light=trace(source,(delta/length[:,None])@R.T)
                seen=(np.abs(pv[:,:2])<=limits*pv[:,2,None]).all(axis=1)&(np.abs(light-length)<.00025)
                result[i+j[seen]]=z[j[seen]]
                lit+=int(seen.sum())
        finally:
            m.geom_group[self.shell]=original
        image=response(result.reshape(H,W),self.rng,self.spatial,self.scale)
        return image,dict(native_pixels=W*H,receiver_in_range=count,projector_visible=lit,
                          valid=int(np.count_nonzero(image)),backend=self.backend,
                          requested_backend=self.requested_backend,ray_engine='mujoco.mj_multiRay',
                          mujoco_version=mj.__version__)
