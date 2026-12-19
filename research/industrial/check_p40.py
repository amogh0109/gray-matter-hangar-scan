"""Run .venv-rebuild/Scripts/python.exe -m research.industrial.check_p40 [--render]."""
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import numpy as np
import trimesh
import mujoco as mj
from rebuild.engine_scene import rig, model_from_meshes, HANGAR, stl_bytes
from rebuild.engine_contacts import contacts
from rebuild.scene_layout import stations
from .p40_mesh import mjcf_parts, head_meshes, add_scanners

HERE=Path(__file__).resolve().parent


def check():
    d=json.loads((HERE/'trial-p40.json').read_text())
    m=json.loads((HERE/'p40-used.json').read_text())
    heads=stations('trial-p40')
    ids=[s['id'] for s in heads]
    assert ids==d['station_ids']==m['station_ids']
    assert len(set(ids))==16 and 10 not in ids and len(ids)+m['reserved_mobile_sensor_count']==20
    assert sum(1<<(i-1) for i in ids)==m['live_mask']['valid']==d['live_mask']['valid']==130559
    assert all(d['bit_by_station_id'][str(i)]==i-1 for i in ids)
    n,h=m['profiles']['0.8mm-120m-normal']
    assert n==80555 and h==round(n*145/360)
    assert 2**31<n*h<m['timing']['scan_duration_s']*m['max_points_s']
    assert abs(2*14.8*5.8-m['power']['capacity_wh'])<1e-8
    assert np.allclose(trimesh.load_scene(HERE/'p40.glb').bounds,
                       [[-.179,-.119,-.25],[.179,.119,.145]])
    tri=trimesh.load_mesh(HANGAR,process=False).triangles
    lo,hi=tri.min(axis=1),tri.max(axis=1)
    overlaps=[]
    for s in heads:
        x,y,z=s['xyz']
        ref,=[r for r in d['tripods'] if s['id'] in r['station_ids']]
        floor=ref['deck_z_m']
        assert np.isclose(z-floor,ref['estimated_instrument_reference_m']+ref['optical_offset_m'])
        assert not s['inverted']
        # Assumed space reservation only, not a validated leg envelope.
        a,b=[x-.65,y-.65,floor+.0001],[x+.65,y+.65,z+.16]
        overlaps.append(int(np.sum(((lo<=b)&(hi>=a)).all(1))))
    model=model_from_meshes({'hangar':stl_bytes(HANGAR)},mjcf_parts(rig(heads,42017)))
    assert model.ngeom==129 and model.nmesh==9
    events=contacts(model)
    print(dict(geoms=model.ngeom,contacts=events,box_candidates=overlaps,
               triangles=sum(len(tris) for _,_,tris in head_meshes()),
               live_mask=m['live_mask']['valid'],rays=n*h,bytes_per_spool=n*h*4))
    assert not events


def render():
    import pygame
    doc=ET.fromstring('<mujoco><visual><headlight ambient=".6 .6 .6" diffuse=".6 .6 .6"/></visual><worldbody><light pos="1 -1 2" dir="-1 1 -2"/></worldbody></mujoco>')
    files=add_scanners(doc,[dict(id=1,xyz=[0,0,0],inverted=False)],group=0)
    model=mj.MjModel.from_xml_string(ET.tostring(doc,encoding='unicode'),files)
    data=mj.MjData(model)
    mj.mj_forward(model,data)
    cam=mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.azimuth=123
    cam.elevation=-16
    cam.lookat[:]=[0,0,-.05]
    cam.distance=.73
    with mj.Renderer(model,height=480,width=640) as renderer:
        renderer.update_scene(data,camera=cam)
        frame=pygame.image.frombytes(renderer.render().tobytes(),(640,480),'RGB')
        pygame.image.save(frame,str(HERE/'p40-mujoco.png'))


if __name__=='__main__':
    check()
    if '--render' in sys.argv:
        render()
