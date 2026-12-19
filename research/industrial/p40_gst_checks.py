"""Checks and estimated-only fixture rejection for the optional GST trial."""
import re
import numpy as np
from .p40_gst import TOL, EYE, DECK_LEVELS


def keep_measured(xyz,estimated_eyes,margin_m):
    """False means reject a return inside a known equipment envelope.
    Only calibrated eye estimates allowed. Mask is deliberately yaw-independent.
    Caller supplies estimated pose/noise allowance in metres. It is not a filter
    for truth or a replacement for physical first-hit occlusion.
    """
    pts=np.asarray(xyz)
    est=np.asarray(estimated_eyes,dtype=float)
    if (pts.ndim!=2 or pts.shape[1]!=3 or est.ndim!=2 or est.shape[1]!=3 or
        not np.isfinite(est).all() or not np.isfinite(margin_m) or margin_m<0):
        raise ValueError('Check estimated equipment centers and uncertainty')
    keep=np.ones(len(pts),dtype=bool)
    if not len(pts):
        return keep
    ext=np.array([.54,.54,EYE])+margin_m
    low,high=pts.min(0)-ext,pts.max(0)+ext
    for eye in est[((est>=low)&(est<=high)).all(1)]:
        below=eye[2]-pts[:,2]
        selection=np.flatnonzero(keep&(below>=-.15-margin_m)&(below<=EYE+.004+margin_m)
                                 &(abs(pts[:,0]-eye[0])<ext[0])&(abs(pts[:,1]-eye[1])<ext[1]))
        if not len(selection):
            continue
        depth=below[selection]
        radial=np.hypot(pts[selection,0]-eye[0],pts[selection,1]-eye[1])
        bound=np.minimum(.54,.17+.34*np.maximum(0,depth+margin_m-.30))
        bound=np.where(depth<=.26+margin_m,.218,bound)
        keep[selection[radial<=bound+margin_m]]=False
    return keep


def inspect_seating(model,events=None):
    """Physics-side check. Classify only verified pad/hangar seating as intended.
    Caller logs both raw events and intended seating. All other events must stop.
    """
    from rebuild.engine_contacts import contacts
    from rebuild.engine_scene import Rays,world_mesh
    import igl
    if events is None:
        events=contacts(model)
    data=Rays(model).data
    hv,hf=world_mesh(model,data,model.geom('hangar').id)
    triangles=hv[hf]
    lo,hi=triangles.min(1),triangles.max(1)
    failures=[]
    actual={}
    station_names={model.body(i).name for i in range(1,model.nbody)
                   if re.fullmatch('S[0-9]{2}',model.body(i).name)}
    if not station_names:
        raise ValueError('No scanner bodies loaded')
    for name in sorted(station_names):
        height=data.body(name).xpos[2]
        deck=min(DECK_LEVELS,key=lambda z:abs(height-EYE-z))
        for leg in range(3):
            key=f'{name}_GST4_pad{leg}'
            gi=model.geom(key).id
            if model.geom_bodyid[gi]!=model.body(name).id:
                raise ValueError('Wrong mounting body')
            vert,_=world_mesh(model,data,gi)
            b,t=vert.min(0),vert.max(0)
            area=((lo<=t+TOL)&(hi>=b-TOL)).all(1)
            surface=area & (abs(triangles[:,:,2]-deck).max(1)<=TOL)
            point=vert.mean(0)
            point[2]=float(b[2])
            ok=(abs(b[2]-deck)<=TOL and surface.any() and not (area&~surface).any())
            if ok:
                probes=np.vstack((vert[vert[:,2]<=b[2]+TOL],point))
                dist2,_,_=igl.point_mesh_squared_distance(probes,hv,hf[surface])
                ok=bool(dist2.max()<=TOL**2)
            record=dict(time=0.,parts=['hangar',key],xyz=point.tolist(),
                        kind='verified GST4 seating' if ok else 'unverified support, stop',
                        deck_z_m=deck)
            if ok:
                actual[key]=(record,b,t)
            else:
                failures.append(record)
    for e in events:
        pair=e['parts']
        if len(pair)==2 and 'hangar' in pair:
            k=pair[1-pair.index('hangar')]
            if k in actual:
                entry,b,t=actual[k]
                p=np.asarray(e['xyz'])
                if (abs(p[2]-entry['deck_z_m'])<=TOL and np.all(p>=b-TOL) and np.all(p<=t+TOL)):
                    continue
        failures.append(e)
    return dict(raw_events=events,planned_seating=[v[0] for v in actual.values()],
                collisions=failures,verified=len(actual)==3*len(station_names) and not failures)
