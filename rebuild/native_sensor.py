"""Physics-only full-resolution ray adapter. Warp queries compiled MuJoCo mesh geoms."""
import math
import numpy as np
import mujoco as mj
import warp as wp
from .engine_scene import world_mesh

wp.config.quiet = True
wp.init()
DEVICE = "cuda:0"

def compiled_mesh(model, exclude=-1):
    data = mj.MjData(model)
    mj.mj_forward(model,data)
    v,f=[],[]
    base=0
    for g in range(model.ngeom):
        if model.geom_bodyid[g]==exclude:
            continue
        if model.geom_type[g]!=mj.mjtGeom.mjGEOM_MESH:
            raise ValueError("Full fixed sensor needs mesh geoms")
        xyz,faces=world_mesh(model,data,g)
        v.append(xyz)
        f.append(faces+base)
        base+=len(xyz)
    return wp.Mesh(points=wp.array(np.vstack(v).astype('f4'),dtype=wp.vec3,device=DEVICE),
                   indices=wp.array(np.vstack(f).ravel().astype('i4'),dtype=wp.int32,device=DEVICE))

@wp.func
def direction(a:float,e:float):
    return wp.vec3(wp.cos(a)*wp.cos(e),wp.sin(a)*wp.cos(e),wp.sin(e))

@wp.func
def coordinates(start:wp.int64,local:int,rows:int):
    idx=start+wp.int64(local)
    return int(idx//wp.int64(rows)),int(idx%wp.int64(rows)),wp.uint32(idx)


@wp.kernel
def index_check(start:wp.int64,rows:int,out:wp.array(dtype=wp.uint32)):
    i=wp.tid()
    c,r,k=coordinates(start,i,rows)
    out[3*i]=wp.uint32(c)
    out[3*i+1]=wp.uint32(r)
    out[3*i+2]=k


@wp.kernel
def acquire(mesh:wp.uint64, origin:wp.vec3, rot:wp.mat33,
            step:float, lo:float, rows:int, start:wp.int64, seed:int,
            angular:float, near:float, far:float, bias:float,
            sigma10:float, sigma25:float, slope:float, dropout:float, ppm:float,
            out:wp.array(dtype=wp.float32)):
    i=wp.tid()
    col,row,idx=coordinates(start,i,rows)
    state=wp.rand_init(seed,int(idx))
    a=float(col)*step+angular*wp.randn(state)
    e=lo+(float(row)+0.5)*step+angular*wp.randn(state)
    ray=rot*direction(a,e)
    hit=wp.mesh_query_ray(mesh,origin,ray,200.0)
    value=float(-1.0)
    if hit.result and hit.t>=near and hit.t<=far:
        sig=sigma10+wp.clamp((hit.t-10.0)/15.0,0.0,1.0)*(sigma25-sigma10)+wp.max(0.0,hit.t-25.0)*slope
        d=hit.t+bias+ppm*hit.t+sig*wp.randn(state)
        if d>=near and d<=far and wp.randf(state)>=dropout:
            value=d
    out[i]=value


def matrix(x):
    return wp.mat33(*x.ravel().tolist())


class Station:
    def __init__(self,model,setup,config,seed,sequence=0):
        sid,origin,rot=setup
        self.mesh=compiled_mesh(model,model.body(f"S{sid:02}").id)
        n=config["noise"]
        rng=np.random.default_rng([seed,sid,1])
        ppm=0.
        if "range_accuracy_ppm" in n:
            # Survey-wide per-instrument offset and scale, independent of scatter.
            # Treat range accuracy as one sigma, with correlated sign across ranges.
            factor=float(rng.standard_normal())
            bias=factor*n["range_accuracy_m"]
            ppm=factor*n["range_accuracy_ppm"]*1e-6
        else:
            bias=rng.uniform(-n['range_error_m'],n['range_error_m'])
        if sequence:
            # Keep the same physical bias. Only the stochastic exposure changes.
            rng=np.random.default_rng([seed,sid,1,sequence])
        cols,self.rows=config['profiles']['1/1']
        self.optics=[self.mesh.id,wp.vec3(*origin),matrix(rot),
                     math.tau/cols,math.radians(config['fov_deg']['elevation'][0]),self.rows]
        self.noise=[int(rng.integers(1,2**31-1)),math.radians(n["angular_sigma_arcsec"]/3600),
                    *config["range_m"],float(bias),n["range_sigma_m_10m"],n["range_sigma_m_25m"],
                    n["extra_point_error_m_per_m_beyond_25"],n["assumed_dropout_fraction"],ppm]

    def sample(self,start,cols,raw=False):
        n=cols*self.rows
        if start<0 or (start+cols)*self.rows>2**32:raise ValueError("Native ray index exceeds uint32")
        buf=wp.empty(n,dtype=wp.float32,device=DEVICE)
        noise=[1,0.,0.,200.,0.,0.,0.,0.,0.,0.] if raw else self.noise
        wp.launch(acquire,dim=n,inputs=self.optics+[wp.int64(start*self.rows)]+noise+[buf],device=DEVICE)
        return buf.numpy().reshape(cols,self.rows)


@wp.kernel
def select_foreground(hangar:wp.uint64,origin:wp.vec3,rot:wp.mat33,
                      heads:wp.array(dtype=wp.vec3),nheads:int,
                      step:float,lo:float,rows:int,start:wp.int64,
                      ranges:wp.array(dtype=float),keep:wp.array(dtype=wp.uint8)):
    i=wp.tid()
    d=ranges[i]
    if d>0.0:
        col,row,idx=coordinates(start,i,rows)
        a=float(col)*step
        e=lo+(float(row)+0.5)*step
        ray=rot*direction(a,e)
        xyz=origin+d*ray
        if wp.abs(xyz[0])<39.96 and wp.abs(xyz[1])<35.96 and xyz[2]>0.04:
            bg=wp.mesh_query_ray(hangar,origin,ray,200.0)
            if bg.result and d<bg.t-0.06:
                near_map=wp.mesh_query_point_no_sign(hangar,xyz,0.04)
                if not near_map.result:
                    visible=bool(True)
                    for j in range(nheads):
                        if wp.length(xyz-heads[j])<=0.20:
                            visible=False
                    if visible:
                        keep[i]=wp.uint8(1)


class MapFilter:
    """Receives only the empty building and estimated scanner transforms."""
    def __init__(self,building,poses,az,el):
        self.mesh=compiled_mesh(building)
        self.heads=wp.array(np.array([p.origin for p in poses],dtype='f4'),dtype=wp.vec3,device=DEVICE)
        self.grid=[float(az[1]-az[0]),float(el[0]-.5*(az[1]-az[0])),len(el)]

    def select(self,pose,start,ranges):
        z=wp.array(ranges.ravel(),dtype=wp.float32,device=DEVICE)
        flags=wp.zeros(z.size,dtype=wp.uint8,device=DEVICE)
        args=[self.mesh.id,wp.vec3(*pose.origin),matrix(pose.rotation),self.heads,len(self.heads)]
        wp.launch(select_foreground,dim=z.size,inputs=args+self.grid+[wp.int64(start),z,flags],device=DEVICE)
        return np.flatnonzero(flags.numpy())

