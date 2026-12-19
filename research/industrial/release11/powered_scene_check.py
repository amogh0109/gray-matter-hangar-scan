"""Bounded CPU-only fit, visual asset and obstruction verification."""
import argparse
import hashlib
import itertools
import json
from pathlib import Path

import mujoco as mj
import numpy as np
import trimesh

from rebuild.engine_scene import HANGAR,Rays,model_from_meshes,rig,stl_bytes
from rebuild.scene_layout import stations
from rebuild import r11_powered_scene as powered
from research.industrial import p40_gst


def cast(rays,eye,unit,exclude):
    ids=np.empty(len(unit),np.int32)
    ranges=np.empty(len(unit),float)
    mj.mj_multiRay(rays.model,rays.data,np.ascontiguousarray(eye,float),
                   np.ascontiguousarray(unit,float).ravel(),None,True,
                   exclude,ids,ranges,None,len(unit),200.)
    return ranges,ids


def probes(states):
    # Deliberately choose a handful of target directions through the modeled
    # case volumes and cable envelope. This is not a native sweep/point cloud.
    sample=np.array(list(itertools.product((-.42,0.,.42),(-.40,0.,.40),(.15,.5,.85))))
    return {s['station']:np.vstack([s['dock']+sample*np.array([.264,.127,.142]),
                                  s['line'][::7]]) for s in states}


def rays_check(base,after,mounts,states):
    old,new=Rays(base),Rays(after)
    targets=probes(states)
    results=[]
    for sid,eye,rotation in mounts:
        checked=0
        own_changed=0
        witness=None
        new_hits=0
        for _,points in targets.items():
            delta=points-eye
            norm=np.linalg.norm(delta,axis=1)
            unit=delta/norm[:,None]
            elev=np.rad2deg(np.arcsin(np.clip((unit@rotation)[:,2],-1.,1.)))
            keep=(norm>=.4)&(norm<=120.)&(elev>=-55.)
            unit=unit[keep]
            if not len(unit):
                continue
            before,old_ids=cast(old,eye,unit,base.body(f'S{sid:02d}').id)
            ahead,new_ids=cast(new,eye,unit,after.body(f'S{sid:02d}').id)
            checked+=len(unit)
            for old_range,new_range,old_id,new_id,direction in zip(before,ahead,
                    old_ids,new_ids,unit):
                if new_range<=0 or (old_range>=0 and new_range>=old_range-.0001):
                    continue
                name=after.geom(int(new_id)).name
                if not name.startswith('PWR_'):
                    raise ValueError('Unexpected changed hit outside power meshes: '+name)
                new_hits+=1
                own_changed+=name.startswith(f'PWR_S{sid:02d}_')
                if witness is None:
                    witness=dict(direction=direction.tolist(),before_m=None if old_range<0 else float(old_range),
                        before_geom=None if old_id<0 else base.geom(int(old_id)).name,
                        after_m=float(new_range),after_geom=name)
        results.append(dict(station=sid,probes=checked,changed_first_hits=new_hits,
                            own_power_hits=own_changed,witness=witness))
    return results


def verify():
    mounts=rig(stations('trial-p40-gst-r08'),42017)
    states=[powered.cable_path(item) for item in mounts]
    base=model_from_meshes({'hangar':stl_bytes(HANGAR)},p40_gst.mjcf_parts(mounts))
    model=model_from_meshes({'hangar':stl_bytes(HANGAR)},powered.mjcf_parts(mounts))
    audit=powered.inspect_seating(model)
    if not audit['verified']:
        raise ValueError('Powered scene contact failure '+str(audit['collisions'][:3]))
    data=Rays(model).data
    clearance=[]
    for sid,*_ in mounts:
        jacket=[i for i in range(model.ngeom) if model.geom(i).name.startswith(
            f'PWR_S{sid:02d}_GEV259_jacket')]
        other=[i for i in range(model.ngeom) if model.geom(i).name.startswith(
            (f'S{sid:02d}_',f'PWR_S{sid:02d}_GKL',f'PWR_S{sid:02d}_GEB'))]
        gap,a,b=min((float(mj.mj_geomDistance(model,data,i,j,.2,None)),i,j)
                    for i in jacket for j in other)
        clearance.append(dict(station=sid,gap_m=gap,parts=[model.geom(a).name,model.geom(b).name]))
    # Use nominal estimated coordinates, including an isolated distant point.
    test_state=states[0]
    test_points=np.vstack((test_state['dock']+[0.,0.,.1],test_state['line'][100],
                           test_state['dock']+[1.,1.,.5]))
    mask=powered.keep_measured(test_points,np.array([mounts[0][1]]),.002)
    if list(mask)!=[False,False,True]:
        raise ValueError('Estimated equipment rejection check failed')
    paths=[]
    for s in states:
        paths.append(dict(station=s['station'],dock=s['dock'].tolist(),socket=s['socket'].tolist(),
                          dock_p2=s['p2'].tolist(),length_m=s['continuous_length_m'],
                          polygonal_mesh_length_m=s['meshed_length_m'],
                          minimum_nominal_bend_radius_m=s['min_curve_radius_m']))
    return dict(scope='engineering equivalent, isolated empty hangar CPU-only',
                geometry_count=model.ngeom,body_count=model.nbody,
                audit=audit,clearance=clearance,cable_paths=paths,
                masking_probe=mask.tolist(),ray_witnesses=rays_check(base,model,mounts,states))


def write_preview(path):
    """Nominal optical-center assembly in existing model/visual contract."""
    scene=trimesh.Scene()
    for name,color,tri in powered.head_meshes():
        mesh=trimesh.Trimesh(vertices=tri.reshape(-1,3),
                             faces=np.arange(3*len(tri)).reshape(-1,3))
        mesh.visual.face_colors=(*color,255)
        scene.add_geometry(mesh,geom_name=name,node_name=name)
    raw=scene.export(file_type='glb')
    with path.open('xb') as f:
        f.write(raw)
    return dict(path=str(path),sha256=hashlib.sha256(raw).hexdigest(),
                parts=len(scene.geometry),bounds=scene.bounds.tolist())


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path,help='New scratch output folder on F')
    args=parser.parse_args()
    args.folder.mkdir(exist_ok=False)
    result=verify()
    result['preview']=write_preview(args.folder/'powered-p40-gst.glb')
    with (args.folder/'receipt.json').open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    print('seats',len(result['audit']['planned_seating']),len(result['audit']['power_seating']),
          'raw contacts',len(result['audit']['raw_events']),
          'qualified connector contacts',len(result['audit']['connector_interfaces']),
          'unexpected',len(result['audit']['collisions']))
    print('minimum jacket convex gap',min(r['gap_m'] for r in result['clearance']))
    print('ray probes',sum(r['probes'] for r in result['ray_witnesses']),
          'changed',sum(r['changed_first_hits'] for r in result['ray_witnesses']),
          'own',sum(r['own_power_hits'] for r in result['ray_witnesses']))
    print('receipt',args.folder/'receipt.json')
