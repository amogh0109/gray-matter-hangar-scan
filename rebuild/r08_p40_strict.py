"""Strict static P40. Both measurement and empty-building rays use official MJWarp.

Kernels only prepare native sensor samples, apply noise, or classify measurements.
This module never converts the scanned object to a separate mesh or reads its
vertices. Inputs for filtering are measured ranges, estimated poses and the
known building. The building-only proximity check is a non-ray distance query.
"""
import math
import numpy as np
import mujoco as mj
import mujoco_warp as mjw
from mujoco_warp._src.types import vec6
import warp as wp

from .engine_scene import world_mesh

DEVICE="cuda:0"
GROUPS=vec6(-1,-1,-1,-1,-1,-1)


@wp.func
def linear(start:wp.int64,k:int,rows:int,stride:int):
    idx=start+wp.int64(k)
    if stride==1:
        return idx
    size=wp.int64((rows+stride//2)//stride)
    return (idx//size*wp.int64(stride)+wp.int64(stride//2))*wp.int64(rows)+idx%size*wp.int64(stride)+wp.int64(stride//2)


@wp.kernel
def make_directions(start:wp.int64,rows:int,stride:int,step:float,low:float,rotation:wp.mat33,
                    seed:int,sigma:float,v:wp.array2d(dtype=wp.vec3)):
    k=wp.tid()
    idx=linear(start,k,rows,stride)
    col=int(idx//wp.int64(rows))
    row=int(idx%wp.int64(rows))
    state=wp.rand_init(seed,int(wp.uint32(idx)))
    a=float(col)*step
    e=low+(float(row)+0.5)*step
    if sigma>0.0:
        a+=sigma*wp.randn(state)
        e+=sigma*wp.randn(state)
    v[0,k]=rotation*wp.vec3(wp.cos(a)*wp.cos(e),wp.sin(a)*wp.cos(e),wp.sin(e))


@wp.kernel
def readout(start:wp.int64,rows:int,stride:int,seed:int,near:float,far:float,bias:float,
            s10:float,s25:float,slope:float,loss:float,ppm:float,
            dist:wp.array2d(dtype=float)):
    k=wp.tid()
    r=dist[0,k]
    z=float(-1.)
    if r>=near and r<=far:
        state=wp.rand_init(seed,int(wp.uint32(linear(start,k,rows,stride))))
        # Consume the two draws used for angular scatter, in their native order.
        da=wp.randn(state)
        de=wp.randn(state)
        sigma=s10+wp.clamp((r-10.)/15.,0.,1.)*(s25-s10)+wp.max(0.,r-25.)*slope
        d=r+bias+ppm*r+sigma*wp.randn(state)
        if d>=near and d<=far and wp.randf(state)>=loss:
            z=d
    dist[0,k]=z


@wp.kernel
def classify(hangar:wp.uint64,eye:wp.vec3,heads:wp.array(dtype=wp.vec3),
             v:wp.array2d(dtype=wp.vec3),measured:wp.array(dtype=float),
             building:wp.array2d(dtype=float),flags:wp.array(dtype=wp.uint8)):
    k=wp.tid()
    d=measured[k]
    if d>0. and d<building[0,k]-.06:
        p=eye+d*v[0,k]
        if wp.abs(p[0])<39.96 and wp.abs(p[1])<35.96 and p[2]>.04:
            # Nearest distance to the known empty map. No object geometry here.
            nearby=wp.mesh_query_point_no_sign(hangar,p,.04)
            if not nearby.result:
                keep=bool(True)
                for i in range(heads.shape[0]):
                    if wp.length(p-heads[i])<=.20:
                        keep=bool(False)
                if keep:
                    flags[k]=wp.uint8(1)


class FixedScene:
    """Single-world official BVH, immutable throughout this pass."""
    def __init__(self,model):
        if not wp.is_cuda_available() or wp.get_device()!=wp.get_device(DEVICE):
            raise RuntimeError('Strict GPU acquisition requires CUDA:0')
        if model.nv or model.nq:
            raise ValueError('Only stationary P40 scenes supported')
        data=mj.MjData(model)
        mj.mj_forward(model,data)
        self.model=model
        self.data=data
        self.m=mjw.put_model(model)
        self.d=mjw.put_data(model,data)
        self.rc=mjw.create_render_context(model,use_textures=False,enable_backface_culling=False,
                                           enabled_geom_groups=list(range(6)))
        mjw.refit_bvh(self.m,self.d,self.rc)
        self.total=0
        self.size=0

    def cast(self,origin,exclude,rotation,start,n,rows,step,low,seed=0,sigma=0.,stride=1):
        if n<1 or start<0 or start+n>2**32 or n>128*32446:
            raise ValueError('Unsupported native block')
        shape=(1,n)
        if n!=self.size:
            self.origins=wp.empty(shape,dtype=wp.vec3)
            self.exclude=wp.empty(n,dtype=int)
            self.v=wp.empty(shape,dtype=wp.vec3)
            self.dist=wp.empty(shape,dtype=float)
            self.ids=wp.empty(shape,dtype=int)
            self.normals=wp.empty(shape,dtype=wp.vec3)
            self.size=n
        self.origins.fill_(wp.vec3(*origin))
        self.exclude.fill_(exclude)
        wp.launch(make_directions,dim=n,inputs=[wp.int64(start),rows,stride,float(step),float(low),
            wp.mat33(*rotation.ravel().tolist()),seed,float(sigma),self.v])
        mjw.rays(self.m,self.d,self.origins,self.v,GROUPS,True,self.exclude,self.dist,
                 self.ids,self.normals,rc=self.rc)
        self.total+=n
        return self.dist


class Station:
    def __init__(self,scene,setup,config,seed,sequence=0):
        self.scene=scene
        sid,self.eye,self.rotation=setup
        self.exclude=scene.model.body(f'S{sid:02}').id
        self.cols,self.rows=config['profiles']['1/1']
        self.step=math.tau/self.cols
        self.low=math.radians(config['fov_deg']['elevation'][0])
        if (self.cols,self.rows)!=(80555,32446) or sequence not in (0,1):
            raise ValueError('Unsupported acquisition profile')
        n=config['noise']
        rng=np.random.default_rng([seed,sid,1])
        factor=float(rng.standard_normal())
        if sequence:
            rng=np.random.default_rng([seed,sid,1,sequence])
        self.seed=int(rng.integers(1,2**31-1))
        self.angular=math.radians(n['angular_sigma_arcsec']/3600)
        self.response=[*config['range_m'],factor*n['range_accuracy_m'],
                       n['range_sigma_m_10m'],n['range_sigma_m_25m'],
                       n['extra_point_error_m_per_m_beyond_25'],n['assumed_dropout_fraction'],
                       factor*n['range_accuracy_ppm']*1e-6]

    def sample(self,start,cols,raw=False):
        if start+cols>self.cols:
            raise ValueError('Native column outside sweep')
        n=cols*self.rows
        idx=start*self.rows
        z=self.scene.cast(self.eye,self.exclude,self.rotation,idx,n,self.rows,self.step,self.low,
                          self.seed,0. if raw else self.angular)
        if not raw:
            wp.launch(readout,dim=n,inputs=[wp.int64(idx),self.rows,1,self.seed,*self.response,z])
        return z.numpy().reshape(cols,self.rows)

    def navigation(self):
        """Compute exactly the ordinary stride-16 navigation taps in advance.
        Same native pixel RNG and static scene. Verify bit equality while streaming
        all raw columns later. This cache is never output as additional samples.
        """
        nav=np.empty(((self.cols+8)//16,(self.rows+8)//16),dtype='<f4')
        for c in range(0,len(nav),1536):
            tile=nav[c:c+1536]
            idx=c*nav.shape[1]
            z=self.scene.cast(self.eye,self.exclude,self.rotation,idx,tile.size,self.rows,
                              self.step,self.low,self.seed,self.angular,16)
            wp.launch(readout,dim=tile.size,inputs=[wp.int64(idx),self.rows,16,self.seed,*self.response,z])
            tile[:]=z.numpy().reshape(tile.shape)
        nav[nav<=0]=np.nan
        return nav


class MapFilter:
    def __init__(self,building,az,el):
        if building.ngeom!=1 or building.geom(0).name!='hangar':
            raise ValueError('Only the known building is permitted for background rejection')
        self.map=FixedScene(building)
        self.rows=len(el)
        self.step=float(az[1]-az[0])
        self.low=float(el[0]-.5*self.step)
        vertices,faces=world_mesh(building,self.map.data,0)
        self.hangar=wp.Mesh(points=wp.array(vertices.astype('f4'),dtype=wp.vec3),
                            indices=wp.array(faces.ravel().astype('i4'),dtype=int))

    def select(self,pose,start,ranges):
        n=ranges.size
        background=self.map.cast(pose.origin,-1,pose.rotation,start,n,self.rows,self.step,self.low)
        heads=wp.array(np.asarray([pose.origin],dtype='f4'),dtype=wp.vec3)
        flags=wp.zeros(n,dtype=wp.uint8)
        measured=wp.array(ranges.ravel(),dtype=float)
        wp.launch(classify,dim=n,inputs=[self.hangar.id,wp.vec3(*pose.origin),heads,
            self.map.v,measured,background,flags])
        return np.flatnonzero(flags.numpy())
