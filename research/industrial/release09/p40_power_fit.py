"""Diagnostic-only GEB271/GKL271 envelope screen; no installed kit geometry.

Checks the documented dimensions against the existing nominal fixture equivalent
using the actual R08 physics mounting perturbation and hangar mesh. No upload,
scan, generated measurement cloud, registration or evaluation is involved.
"""
import itertools
import json
from pathlib import Path

import igl
import mujoco as mj
import numpy as np
import trimesh

from rebuild.engine_contacts import intersection
from rebuild.engine_scene import HANGAR,Rays,model_from_meshes,rig,stl_bytes,world_mesh
from rebuild.scene_layout import stations
from research.industrial import p40_gst


LAYOUT='trial-p40-gst-r08'
SEED=42017
PACK_SIZE=np.array([.264,.127,.142])  # dock footprint and separate catalog heights summed
OFFSET=np.array([-.30,0.,0.])
EPS=.0005  # intentional resting plane excluded from collision screen


def box(center,size):
    mesh=trimesh.creation.box(extents=size)
    return mesh.vertices+center,mesh.faces


def envelope(center,margin=0.):
    # Expand sides and top only, keeping the intended resting surface.
    dimensions=PACK_SIZE+np.array([2*margin,2*margin,margin])
    p=center+np.array([0.,0.,dimensions[2]/2+EPS])
    return p,dimensions,box(p,dimensions)


def screen(scene,center,margin):
    p,size,mesh=envelope(center,margin)
    result=[]
    lo,hi=mesh[0].min(0),mesh[0].max(0)
    for name,v,f in scene:
        if not ((v.min(0)<=hi)&(v.max(0)>=lo)).all():
            continue
        hit=intersection(mesh,(v,f),inside=(False,False) if name=='hangar' else None)
        if hit:
            result.append(dict(geometry=name,xyz=np.asarray(hit[0]).tolist(),kind=hit[1]))
    return result


def expanded_clearance(scene,center):
    """Bracket the first axis-aligned side/top expansion contact."""
    low,high=.01,.15
    if screen(scene,center,low):
        raise ValueError('The 10 mm margin already conflicts')
    if not screen(scene,center,high):
        return dict(clear_expansion_m=high,first_conflicting_expansion_m=None,
                    conflict=None)
    for _ in range(8):
        middle=(low+high)/2
        if screen(scene,center,middle):
            high=middle
        else:
            low=middle
    return dict(clear_expansion_m=low,first_conflicting_expansion_m=high,
                conflict=screen(scene,center,high)[0])


def deck_probes(rays,center):
    xy=np.array(list(itertools.product(np.linspace(-.132,.132,5),np.linspace(-.0635,.0635,5))))
    dz=[]
    for x,y in xy:
        probe=center+[x,y,.20]
        t=rays.trace(probe,np.array([[0.,0.,-1.]]))[0]
        dz.append(abs(float(t)-.20))
    return max(dz)


def segment_hits(a,b,geometry):
    direction=b-a
    length=np.linalg.norm(direction)
    unit=np.ascontiguousarray(direction/length)
    result=[]
    for name,v,f in geometry:
        # libigl 2.6 Python first=True can return an uninitialized hit for a
        # miss. The full hit list was verified against an analytic box.
        hits=igl.ray_mesh_intersect(np.ascontiguousarray(a),unit,
                                    np.ascontiguousarray(v),np.ascontiguousarray(f),False)
        valid=[h for h in hits if 0<=h[0]<len(f) and 0<=h[1]<length]
        if valid:
            result.append(dict(geometry=name,distance_m=float(min(h[1] for h in valid))))
    return result


def sockets_and_length(center,eye,rotation,fixture):
    # Existing equivalent has two lower sockets; actual P40 port and P2
    # connector geometry are not dimensioned. Both possible positions are
    # screened only for straight-line length and idealized line clearance.
    sockets=eye+np.array([[-.044,-.056,-.237],[.044,-.056,-.237]])@rotation.T
    candidates=np.array(list(itertools.product((-.132,.132),(-.04,0.,.04),(.025,.065))))+center
    distances=np.linalg.norm(sockets[:,None,:]-candidates[None,:,:],axis=2)
    ideal_clear=0
    min_dist=0.
    direct_min=np.inf
    straight_intersections=0
    first_straight_hit=None
    supports=[(name,v,f) for name,v,f in fixture if 'GST' in name or 'GDF' in name]

    def clearance(line,geometry=supports):
        closest=np.inf
        for _,v,f in geometry:
            d2,_,_=igl.point_mesh_squared_distance(line,v,f)
            closest=min(closest,float(np.sqrt(d2.min())))
        return closest

    # A small margin check of the cable centerline, omitting the first
    # 100 mm of uncertain connector exit. This cannot validate a bend.
    for port in sockets:
        for endpoint in candidates:
            vector=endpoint-port
            line=port+np.linspace(.08,.995,101)[:,None]*vector
            gap=clearance(line)
            direct_min=min(direct_min,gap)
            min_dist=max(min_dist,gap)
            ideal_clear+=gap>.01
            hits=segment_hits(port,endpoint,supports)
            if hits:
                straight_intersections+=1
                if first_straight_hit is None:
                    first_straight_hit=hits[0]
    # Explore a single-bend centerline around the crown only. Endpoints and
    # directions remain approximations. No corner represents a legal cable
    # bend, connector strain-relief geometry, or secured cabling.
    bent_count=0
    shortest=3.
    best=None
    for port in sockets:
        for x,y in itertools.product((-.16,-.21,-.26),(-.12,-.17,-.22)):
            turn=np.array([eye[0]+x,eye[1]+y,port[2]])
            for endpoint in candidates:
                length=float(np.linalg.norm(turn-port)+np.linalg.norm(endpoint-turn))
                if length>1.8:
                    continue
                line=np.vstack([port+np.linspace(.15,1.,24)[:,None]*(turn-port),
                                turn+np.linspace(0.,.995,101)[:,None]*(endpoint-turn)])
                gap=clearance(line)
                if gap>.01:
                    bent_count+=1
                    if length<shortest:
                        shortest=length
                        best=dict(waypoints=[port.tolist(),turn.tolist(),endpoint.tolist()],
                                  length_m=length,sampled_support_clearance_m=gap)
    if best:
        a,b,c=np.array(best['waypoints'])
        # Head/socket geometry is uncalibrated. Beyond an explicitly
        # excluded initial 50 mm, also screen head + support, not just legs.
        start=a+(b-a)*(.05/np.linalg.norm(b-a))
        points=np.vstack([np.linspace(start,b,60),np.linspace(b,c,180)])
        best['sampled_all_fixture_clearance_after_initial_50mm_m']=clearance(points,fixture)
        best['all_fixture_centerline_hits_after_initial_50mm']=(segment_hits(start,b,fixture)+
                                                               segment_hits(b,c,fixture))
        best['support_centerline_hits_full_path']=(segment_hits(a,b,supports)+segment_hits(b,c,supports))
    return dict(approximate_straight_length_m=[float(distances.min()),float(distances.max())],
                idealized_centerlines_over_10mm_from_support=ideal_clear,
                idealized_centerline_candidates=int(distances.size),
                best_sampled_support_clearance_m=min_dist,
                lowest_sampled_support_clearance_m=direct_min,
                straight_support_intersection_count=straight_intersections,
                example_straight_support_intersection=first_straight_hit,
                idealized_bent_supported_centerline_count=bent_count,
                shortest_idealized_bent_centerline=best,
                exact_route_qualified=False)


def cuboid_targets(center):
    p,size,_=envelope(center)
    # A few face interior targets for a positive obstruction witness.
    points=[]
    for axis in range(3):
        other=[i for i in range(3) if i!=axis]
        for side in (-.49,.49):
            for u,v in itertools.product((-.35,0.,.35),repeat=2):
                local=np.zeros(3)
                local[axis]=side*size[axis]
                local[other]=[u*size[other[0]],v*size[other[1]]]
                points.append(p+local)
    return np.array(points)


def visibility(base,augmented,mounts,centers):
    first,second=Rays(base),Rays(augmented)

    def cast(rays,eye,unit,exclude):
        ids=np.empty(len(unit),np.int32)
        ranges=np.empty(len(unit),float)
        mj.mj_multiRay(rays.model,rays.data,np.ascontiguousarray(eye,dtype=float),
                       np.ascontiguousarray(unit,dtype=float).ravel(),None,True,
                       exclude,ids,ranges,None,len(unit),200.)
        return ranges,ids

    results=[]
    for sid,eye,rotation in mounts:
        own=base.body(f'S{sid:02d}').id
        own_after=augmented.body(f'S{sid:02d}').id
        checks=own_visible=0
        changed=[]
        for other,center in centers.items():
            targets=cuboid_targets(center)
            relative=targets-eye
            norm=np.linalg.norm(relative,axis=1)
            unit=relative/norm[:,None]
            angles=np.rad2deg(np.arcsin((unit@rotation)[:,2]))
            in_view=(angles>=-55.)&(angles<=90.)&(norm>=.4)&(norm<=120.)
            if sid==other:
                own_visible=int(in_view.sum())
            unit=unit[in_view]
            if not len(unit):
                continue
            before,ids_before=cast(first,eye,unit,own)
            after,ids_after=cast(second,eye,unit,own_after)
            checks+=len(unit)
            for d,e,ib,ia,ray in zip(before,after,ids_before,ids_after,unit):
                if e>0 and (d<0 or e<d-.0001):
                    part=augmented.geom(int(ia)).name
                    if not part.startswith('fit_cube_'):
                        raise ValueError('Unexpected changed first hit '+part)
                    changed.append(dict(aimed_envelope=other,
                                        before_m=None if d<0 else float(d),
                                        before_geom=None if ib<0 else base.geom(int(ib)).name,
                                        after_m=float(e),after_geom=part,direction=ray.tolist()))
        results.append(dict(station=sid,diagnostic_rays_tested=checks,
                            own_envelope_targets_in_nominal_fov=own_visible,
                            changed_first_hits=len(changed),
                            witness=changed[0] if changed else None))
    return results


def native_distances(model,mounts):
    """MuJoCo convex geometry distances complement exact triangle checks.

    Hangar hulls fill concave space, so only the local tripod is queried here.
    """
    data=Rays(model).data
    result=[]
    for sid,*_ in mounts:
        pack=model.geom(f'fit_cube_{sid}').id
        candidates=[(float(mj.mj_geomDistance(model,data,pack,i,.5,None)),model.geom(i).name)
                    for i in range(model.ngeom) if model.geom(i).name.startswith(f'S{sid:02d}_')]
        distance,part=min(candidates)
        result.append(dict(station=sid,nearest_convex_geom_distance_m=distance,part=part))
    return result


def main():
    mounts=rig(stations(LAYOUT),SEED)
    defs,bodies,files=p40_gst.mjcf_parts(mounts)
    base=model_from_meshes({'hangar':stl_bytes(HANGAR)},(defs,bodies,files))
    data=Rays(base).data
    geometry=[(base.geom(i).name,*world_mesh(base,data,i)) for i in range(base.ngeom)]
    hangar_rays=Rays(model_from_meshes({'hangar':stl_bytes(HANGAR)}))
    fit=[]
    centers={}
    extras=[]
    for sid,eye,rotation in mounts:
        center=np.array([eye[0],eye[1],round(eye[2]-p40_gst.EYE)])+OFFSET
        centers[sid]=center
        p,size,_=envelope(center)
        xyz=' '.join(map(str,p))
        half=' '.join(map(str,size*.5))
        extras.append(f'<geom name="fit_cube_{sid}" type="box" pos="{xyz}" size="{half}" group="3"/>')
        fixture=[item for item in geometry if item[0].startswith(f'S{sid:02d}_')]
        fit.append(dict(station=sid,center=center.tolist(),
                        deck_probe_max_error_m=deck_probes(hangar_rays,center),
                        envelope_conflicts=screen(geometry,center,0.),
                        expanded_10mm_conflicts=screen(geometry,center,.01),
                        axis_expansion_clearance=expanded_clearance(geometry,center),
                        cable=sockets_and_length(center,eye,rotation,fixture)))
    after=model_from_meshes({'hangar':stl_bytes(HANGAR)},(defs,bodies+''.join(extras),files))
    result=dict(status='DIMENSIONAL_SCREEN_ONLY',layout=LAYOUT,seed=SEED,
                envelope_m=PACK_SIZE.tolist(),candidate_offset_m=OFFSET.tolist(),
                physical_kit_qualified=False,stations=fit,
                native_fixture_distances=native_distances(after,mounts),
                empty_scene_ray_witnesses=visibility(base,after,mounts,centers))
    print(json.dumps(result,indent=2,allow_nan=False))


if __name__=='__main__':
    main()
