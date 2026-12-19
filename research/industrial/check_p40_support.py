"""Empty-building installation checks only, never a replacement for the equipment.
No production geometry. Clearance reservations include the entire candidate support.
"""
import json
from pathlib import Path
import math
import numpy as np
import trimesh
from scipy.spatial import distance
from rebuild.engine_scene import HANGAR, stl_bytes, model_from_meshes, Rays, rig
from rebuild.scene_layout import stations

HERE=Path(__file__).resolve().parent


def check():
    d=json.loads((HERE/'trial-p40.json').read_text())
    heads=stations('trial-p40')
    assert d['stations']==heads
    hangar=trimesh.load_mesh(HANGAR,process=False)
    lo,hi=hangar.triangles.min(1),hangar.triangles.max(1)
    rays=Rays(model_from_meshes({'hangar':stl_bytes(HANGAR)}))
    # 1.02 m published stand diameter. Foot hole radius unknown.
    stand_r=.51
    reserve=.65
    directions=np.deg2rad(np.arange(0,360,30))
    offsets=np.array([[0.,0.,0.]]+[[r*math.cos(t),r*math.sin(t),0.] for r in (.25,stand_r)
                      for t in directions])
    results=[]
    for sid,p,rotation in rig(heads,42017):
        reference=p-rotation[:,2]*.25
        deck=next(t['deck_z_m'] for t in d['tripods'] if sid in t['station_ids'])
        floor_errors=[]
        for point in reference+offsets:
            dz=rays.trace(point,np.array([[0.,0.,-1.]]))[0]
            floor_errors.append(abs(point[2]-dz-deck))
        assert max(floor_errors)<1e-4
        x,y=reference[:2]
        a=np.array([x-reserve,y-reserve,deck+.0001])
        b=np.array([x+reserve,y+reserve,p[2]+.16])
        # Broad phase is conservative. Zero candidates means zero triangle intersections
        # inside this entire prism, including any leg arrangement contained in it.
        overlaps=int(np.sum(((lo<=b)&(hi>=a)).all(1)))
        assert overlaps==0
        # Three equally spaced radial legs. This bound uses the instrument reference
        # and EXTERIOR of the GST4. Hinge and clamp positions are not supplied.
        radial_axis=np.array([np.sign(x),0]) if abs(x)>abs(y) else np.array([0,np.sign(y)])
        theta=math.atan2(radial_axis[1],radial_axis[0])+np.arange(3)*2*math.pi/3
        feet=np.tile([x,y,deck],(3,1))
        feet[:,:2]+=stand_r*np.column_stack((np.cos(theta),np.sin(theta)))
        along=distance.cdist([reference],feet)[0]
        assert np.all(np.abs(feet[:,:2]-[x,y])<=reserve)
        # Horizontal projection of a full 360 degree sweep of the specified head.
        assert math.hypot(.179,.119)+.25*.003 < reserve
        results.append(dict(id=sid,z=deck,axis=[x,y],max_axis_to_outer_m=float(along.max()),
                            prism_candidates=overlaps,max_floor_error_m=max(floor_errors)))
    assert len(results)==16
    minimum=min(float(distance.pdist(np.array([s['axis'] for s in results if s['z']==z])).min())
                for z in (0,12))
    assert minimum>2*math.sqrt(2)*reserve
    # Object-independent rail check. Angular sweep is only for obstruction screening.
    el=np.deg2rad(np.arange(-55,-.01,.25))
    directions=np.column_stack((np.zeros(len(el)),np.cos(el),np.sin(el)))
    # Use real selected stations at both installation hypotheses.
    checks=[]
    for s in heads:
        if s['xyz'][2]<10: continue
        p=np.array(s['xyz'])
        n=np.zeros(3)
        j=int(np.argmax(abs(p[:2])))
        n[j]=-np.sign(p[j])
        vectors=directions[:,1,None]*n+directions[:,2,None]*[0,0,1]
        for delta in (0,-.023):
            ranges=rays.trace(p+[0.,0.,delta],vectors)
            checks.append(int(np.sum((ranges>0)&(ranges<2))))
    assert len(checks)==16
    return dict(assumption='screening only, no physical leg model or object',deck_probes=len(results)*len(offsets),
                max_floor_error_m=max(s['max_floor_error_m'] for s in results),
                reservations_clear=sum(s['prism_candidates']==0 for s in results),
                minimum_center_separation_m=minimum,
                upper_bound_axis_to_outer_m=max(s['max_axis_to_outer_m'] for s in results),
                reserve_beyond_stand_m=reserve-stand_r,deck_side_allowance_m=.75-stand_r,
                nominal_rail_grazing_deg=math.degrees(math.atan2(1.65-1.1,.75)),
                rays_per_section=len(el),short_hangar_ray_counts_1650mm=checks[::2],
                short_hangar_ray_counts_1627mm=checks[1::2])


def rail_sensitivity():
    """Optional hangar-only test of small shifts. Not a scanner point cloud."""
    rays=Rays(model_from_meshes({'hangar':stl_bytes(HANGAR)}))
    az,el=np.meshgrid(np.arange(-80,81),np.deg2rad(np.arange(-55,-.01,.25)))
    deg,el=az.ravel(),el.ravel()
    az=np.deg2rad(deg)
    out={}
    for s in stations('trial-p40'):
        if s['id'] not in (9,11):
            continue
        x,y,z=s['xyz']
        vectors=np.column_stack((np.sin(az)*np.cos(el),-np.sign(y)*np.cos(az)*np.cos(el),np.sin(el)))
        for dx in (0,.25,.4,.5,.65,.75,-.5):
            h=rays.trace(np.array([x+dx,y,z]),vectors)
            out[f"{s['id']} {dx}"]=[int(((h>0)&(h<3)&(abs(deg)<=w)).sum()) for w in (0,15,30,60,80)]
    return out


if __name__=='__main__':
    import sys
    print(json.dumps(check(),indent=2))
    if '--shifts' in sys.argv:
        print(json.dumps(rail_sensitivity()))
