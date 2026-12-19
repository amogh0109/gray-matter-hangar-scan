"""NVIDIA Warp ray queries for static MuJoCo optical meshes, physics-side only."""
import numpy as np
import mujoco as mj
import warp as wp
from .engine_scene import world_mesh


@wp.kernel
def trace_mesh(mesh:wp.uint64,origin:wp.vec3,v:wp.array(dtype=wp.vec3),
               limit:float,out:wp.array(dtype=wp.float32)):
    i=wp.tid()
    hit=wp.mesh_query_ray(mesh,origin,v[i],limit)
    if hit.result:
        out[i]=hit.t
    else:
        out[i]=-1.0


class StaticRays:
    def __init__(self,model,data):
        wp.config.quiet=True
        wp.init()
        self.device='cuda:0'
        if not wp.is_cuda_available():
            raise RuntimeError('CUDA unavailable')
        v,f=[],[]
        offset=0
        for i in range(model.ngeom):
            if model.geom_group[i]!=0:
                continue
            if model.geom_type[i]!=mj.mjtGeom.mjGEOM_MESH or model.body_weldid[model.geom_bodyid[i]]!=0:
                raise RuntimeError('Expected only stationary optical meshes')
            xyz,faces=world_mesh(model,data,i)
            v.append(xyz)
            f.append(faces+offset)
            offset+=len(xyz)
        self.mesh=wp.Mesh(points=wp.array(np.vstack(v).astype('f4'),dtype=wp.vec3,device=self.device),
                          indices=wp.array(np.vstack(f).ravel().astype('i4'),dtype=wp.int32,device=self.device))

    def trace(self,origin,directions,limit):
        rays=wp.array(np.ascontiguousarray(directions,dtype='f4'),dtype=wp.vec3,device=self.device)
        out=wp.empty(len(directions),dtype=wp.float32,device=self.device)
        wp.launch(trace_mesh,dim=len(directions),inputs=[self.mesh.id,wp.vec3(*origin),rays,float(limit),out],
                  device=self.device)
        return out.numpy().astype(float)
