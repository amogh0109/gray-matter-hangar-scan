"""Run from project root. No target object or acquisition. Intentionally exercise faults."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
from rebuild.engine_scene import HANGAR, stl_bytes, model_from_meshes, rig, Rays
from rebuild.scene_layout import stations
from rebuild.mobile_rig import add_robot
from . import p40_gst as gst
from .p40_gst_checks import inspect_seating,keep_measured

HERE=Path(__file__).resolve().parent


def model_for(placements,alter=0):
    assets,bodies,files=gst.mjcf_parts(placements)
    if alter:
        root=ET.fromstring('<fixture>'+bodies+'</fixture>')
        pad=root.find('.//geom[@name="S01_GST4_pad0"]')
        shift=np.fromstring(pad.get('pos'),sep=' ')
        shift[2]+=alter
        pad.set('pos',' '.join(map(str,shift)))
        bodies=''.join(ET.tostring(b,encoding='unicode') for b in root)
    return model_from_meshes({'hangar':stl_bytes(HANGAR)},(assets,bodies,files))


def rover_fault():
    root=ET.fromstring('<mujoco><compiler fusestatic="false"/><asset/><worldbody/></mujoco>')
    files=gst.add_scanners(root,[dict(id=1,xyz=[0.,0.,1.65],inverted=False)],group=0)
    add_robot(root,[1.5,0],driven=True)
    model=mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'),files)
    data=mj.MjData(model)
    def hit(x):
        data.joint('mobile_x').qpos[0]=x-1.5
        mj.mj_forward(model,data)
        return sorted(set(name for c in data.contact for i in c.geom
                          if (name:=model.geom(i).name).startswith('S01_')))
    assert not hit(1.5)
    blocked=hit(.65)
    assert any('GST120' in name for name in blocked)
    # Probe the true limb visually represented at rover laser height.
    ray=Rays(model)
    distances=ray.trace(np.array([1.,0.,.3083]),np.array([[-1.,0.,0.]]))
    assert 0<distances[0]<.9
    return blocked,float(distances[0])


def render():
    import pygame
    root=ET.fromstring('<mujoco><visual><global offwidth="800" offheight="1024"/><headlight ambient=".48 .48 .48" diffuse=".45 .45 .45"/></visual><worldbody><light pos="1 -1 3" dir="-1 1 -3"/></worldbody></mujoco>')
    files=gst.add_scanners(root,[dict(id=1,xyz=[0,0,1.65],inverted=False)],group=0)
    model=mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'),files)
    data=mj.MjData(model)
    mj.mj_forward(model,data)
    cam=mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.azimuth=108
    cam.elevation=-13
    cam.lookat[:]=[0,0,.865]
    cam.distance=2.56
    with mj.Renderer(model,height=1024,width=800) as renderer:
        renderer.update_scene(data,camera=cam)
        img=pygame.image.frombytes(renderer.render().tobytes(),(800,1024),'RGB')
        pygame.image.save(img,str(HERE/'p40-gst.png'))


def main(layout='trial-p40-gst'):
    source=json.loads((HERE/(layout+'.json')).read_text())
    assert source['mesh']=='research.industrial.p40_gst'
    original=stations(layout)
    assert len(original)==16 and {s['id'] for s in original}==set(range(1,18))-{10}
    assert source['reserved_mobile_sensor_count']==4
    assert sum(1<<(s['id']-1) for s in original)==130559
    assert sorted(i for r in source['tripods'] for i in r['station_ids'])==source['station_ids']
    setup=rig(original,42017)
    m=model_for(setup)
    checked=inspect_seating(m)
    assert checked['verified'] and len(checked['planned_seating'])==48
    for dz in (.003,-.003):
        fault=inspect_seating(model_for(original[:1],dz))
        assert not fault['verified'] and fault['collisions']
    v=np.concatenate([t.reshape(-1,3) for _,_,t in gst.head_meshes()])
    assert not keep_measured(v,np.zeros((1,3)),0.).any()
    probes=np.array([[.55,0.,-1.64],[0.,0.,.21],[.39,0.,-.03],[0.,0.,-1.]])
    assert keep_measured(probes,np.zeros((1,3)),.005).tolist()==[True,True,True,False]
    # Bounded installation error uses the conservative uncertainty margin.
    for _,p,R in setup:
        assert not keep_measured(v@R.T+p,np.array([p+[.01,-.01,.005]]),.025).any()
    dr=rover_fault()
    return dict(layout=layout,geoms=m.ngeom,body_mesh_count=m.nmesh-1,
                raw_contact_events=len(checked['raw_events']),verified_pad_seats=len(checked['planned_seating']),
                collisions=checked['collisions'],detected_pad_faults_mm=[3,-3],
                rover_verified_interference=dr[0],test_ray_range_m=dr[1],
                nominal_vertices_tested=len(v),actual_object_checked=False)


if __name__=='__main__':
    import sys
    if '--render' in sys.argv:
        render()
    print(json.dumps(main(next((a for a in sys.argv[1:] if a.startswith('trial-')),'trial-p40-gst')),indent=2))
