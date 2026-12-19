"""Display-only mesh adapters. Neither acquisition nor planning imports this module."""
from functools import lru_cache
import json
import struct
import xml.etree.ElementTree as ET

import numpy as np


@lru_cache(maxsize=3)
def meshes(name):
    if name in ("scanner","p40","p40-gst"):
        if name=="p40-gst":
            from research.industrial.p40_gst import head_meshes
        elif name=="p40":
            from research.industrial.p40_mesh import head_meshes
        else:
            from .fixed_mesh import head_meshes
        return [(k, list(rgb), [0,0,0], t.reshape(-1,3)) for k,rgb,t in head_meshes()]
    if name != "rover":
        raise ValueError("Unknown product")
    import trimesh
    from .mobile_rig import add_robot, WHEELS
    root = ET.fromstring("<mujoco><asset/><worldbody/></mujoco>")
    base = add_robot(root, (0,0))
    assets = {e.get("name"):e.get("file") for e in root.findall("asset/mesh")}
    # Read the rig's zero-pose visual transforms, without compiling a second
    # independent physics model in each viewer. MuJoCo supplies the motion log.
    def transform(element):
        mat = trimesh.transformations.quaternion_matrix(np.fromstring(
            element.get("quat","1 0 0 0"),sep=" "))
        mat[:3,3] = np.fromstring(element.get("pos","0 0 0"),sep=" ")
        return mat
    result = []
    def visit(body,parent):
        frame = parent @ transform(body)
        for geom in body.findall("geom"):
            name = geom.get("name").removeprefix("mobile_")
            pivot = frame[:3,3].tolist() if name in WHEELS else [0,0,0]
            path = assets[geom.get("mesh")]
            mesh = trimesh.load_mesh(path,process=False)
            matrix = frame @ transform(geom)
            matrix[:3,3] -= pivot
            vertices = trimesh.transform_points(mesh.vertices,matrix)
            rgb = np.rint(np.fromstring(geom.get("rgba"),sep=" ")[:3]*255).astype(int).tolist()
            result.append((name,rgb,pivot,vertices[mesh.faces].reshape(-1,3).astype("<f4")))
        for part in body.findall("body"):
            visit(part,frame)
    visit(base,np.eye(4))
    return result


@lru_cache(maxsize=3)
def product(name):
    parts = meshes(name)
    meta = json.dumps([[k,c,p,len(t)] for k,c,p,t in parts]).encode("ascii")
    meta += b" " * (-len(meta) % 4)
    return b"".join([struct.pack("<I",len(meta)), meta] + [t.tobytes() for *_,t in parts])


def p40_guide():
    """Unit-radius P40 field boundary in its local optical frame."""
    a=np.linspace(0,2*np.pi,41)
    e=np.deg2rad(np.linspace(-55,90,31))
    def sphere(az,el):
        return np.array(np.broadcast_arrays(np.cos(az)*np.cos(el),
                        np.sin(az)*np.cos(el),np.sin(el))).T
    arcs=[sphere(a,e[0]),sphere(a,0.)]
    for az in np.arange(8)*np.pi/4:
        arcs.append(np.vstack((np.zeros(3),sphere(az,e))))
    return np.concatenate([np.stack((c[:-1],c[1:]),axis=1) for c in arcs]).tolist()


def guides():
    """Nominal preview only. The measured run uses reported station estimates."""
    from .hardware import fov_segments, stations
    from .mobile_rig import CAMERA, LASERS, WHEELS
    from .runner import HERE, read_json
    config = read_json(HERE / "mobile_config.json")["sensors"]
    rays = []
    h,v = np.deg2rad(config[0]["fov_deg"])/2
    length = config[0]["range_m"][1]
    corners = np.array(CAMERA) + length*np.array([[1,i*np.tan(h),j*np.tan(v)]
                                                 for i,j in [(1,1),(-1,1),(-1,-1),(1,-1)]])
    for i,pt in enumerate(corners):
        rays.extend([[CAMERA,pt],[pt,corners[i-1]]])
    acquisition=[]
    outer,inner=(config[1][k]*.5 for k in ("simulated_fov_deg","navigation_fov_deg"))
    distance=config[1]["range_m"][1]
    for x,y,z,yaw in LASERS:
        for sign in (-1,1):
            angles=np.deg2rad(yaw+sign*np.linspace(inner,outer,9))
            rim=np.column_stack([x+distance*np.cos(angles),y+distance*np.sin(angles),np.full_like(angles,z)])
            acquisition.extend(zip(rim[:-1],rim[1:]))
            acquisition.extend([[[x,y,z],pt] for pt in rim[1::2]])
        a = np.deg2rad(np.linspace(yaw-inner,yaw+inner,61))
        arc = np.column_stack([x+distance*np.cos(a),y+distance*np.sin(a),np.full_like(a,z)])
        rays.extend(zip(arc[:-1],arc[1:]))
        rays.extend([[[x,y,z],pt] for pt in arc[::10]])
    return dict(stations=stations(), p40=p40_guide(), fixed=fov_segments(steps=20).tolist(),
                rover=np.array(rays).tolist(),acquisition=np.array(acquisition).tolist(), wheels=WHEELS)

