"""Opt-in engineering representation of Leica's factory P40 external power kit.

No legacy provider is modified. Geometry matches published casing dimensions;
internal trim, docking datum, connector and cable cross sections are engineering
envelopes inferred from the manufacturer illustrations, pending measurement.
"""
import math
import re
from functools import lru_cache
import xml.etree.ElementTree as ET

import igl
import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import brentq
from scipy.spatial import cKDTree
import trimesh

from research.industrial import p40_gst,p40_gst_checks
from .p40_trial import R08_IDS

DOCK_SIZE=np.array([.264,.127,.082])
PACK_SIZE=np.array([.248,.095,.060])
OFFSET=np.array([-.30,0.,0.])
CABLE_LENGTH=1.80
# Assumed clearance envelopes. No published GEV259 jacket or connector OD.
CABLE_RADIUS=.007
CONNECTOR_RADIUS=.010
CONNECTOR_LENGTH=.035
GEOMETRY_SOURCE='research/industrial/release09/p40-extended-power.md'


def _v(a):
    return ' '.join(f'{x:.12g}' for x in a)


def _rounded_case(width,depth,height,bottom,corner):
    """Round the casing silhouette to match the source diagrams/images.

    Overall dimensions are documented. The corner and edge relief are
    approximate visual geometry inside the published gross dimension.
    """
    vertices=[]
    for z,inset in ((bottom,corner*.40),(bottom+corner*.4,0.),
                    (bottom+height-corner*.4,0.),(bottom+height,corner*.4)):
        w,d=width/2-inset,depth/2-inset
        r=corner-inset
        for j,(sx,sy) in enumerate(((1,1),(-1,1),(-1,-1),(1,-1))):
            for angle in np.linspace(j*np.pi/2,(j+1)*np.pi/2,5):
                vertices.append([sx*(w-r)+r*np.cos(angle),sy*(d-r)+r*np.sin(angle),z])
    return trimesh.convex.convex_hull(np.array(vertices))


def _cylinder(a,b,radius,n=16):
    return trimesh.creation.cylinder(radius=radius,sections=n,segment=np.array([a,b]))


@lru_cache(maxsize=1)
def kit_meshes():
    """Two real article-number housings with source-specific trim/color."""
    dock=_rounded_case(*DOCK_SIZE,0.,.006)
    battery=_rounded_case(*PACK_SIZE,DOCK_SIZE[2],.008)
    result=[('GKL271_766784',(33,34,36),dock),
            ('GEB271_766783',(214,35,31),battery)]
    # The published source depicts a dark front control strip, three
    # indicators, select button, slot/lock and three keyed output/input jacks
    # on the short end. Their locations are approximations within the case.
    panel=trimesh.creation.box(extents=[.112,.002,.026])
    panel.apply_translation([.056,-.062,.041])
    result.append(('GKL271_controls',(66,69,70),panel))
    for i,x in enumerate([.048,.065,.082]):
        result.append((f'GKL271_indicator{i}',(103,204,116),
                       _cylinder([x,-.0635,.046],[x,-.062,.046],.0025)))
    result.append(('GKL271_select',(193,199,200),
                   _cylinder([.106,-.0635,.041],[.106,-.062,.041],.006)))
    for i,y in enumerate([-.04,0.,.04]):
        tint=(151,35,33) if i==0 else (160,165,167)
        result.append((f'GKL271_jack{i}',tint,
                       _cylinder([.130,y,.055],[.132,y,.055],.007)))
    # The unengaged stock clip is depicted as a small return on the side of
    # the dock. This is a conservatively conspicuous clearance estimate;
    # it is not a confirmed attachment interface or separately sourced clip.
    clip=trimesh.creation.box(extents=[.055,.009,.032])
    clip.apply_translation([-.048,.066,.027])
    result.append(('GKL271_factory_clip_envelope',(64,66,69),clip))
    return tuple(result)


def _station(item):
    if isinstance(item,dict):
        if item.get('inverted'):
            raise ValueError('Powered kit only qualified on upright P40/GST')
        sid,eye,rotation=item['id'],np.asarray(item['xyz'],float),np.eye(3)
    else:
        sid,eye,rotation=item
        eye,rotation=np.asarray(eye,float),np.asarray(rotation,float)
    if sid not in R08_IDS or eye.shape!=(3,) or rotation.shape!=(3,3):
        raise ValueError('Expected an upright Release 08 P40 installation')
    deck=min(p40_gst.DECK_LEVELS,key=lambda d:abs(eye[2]-p40_gst.EYE-d))
    if abs(eye[2]-deck-p40_gst.EYE)>.004 or np.linalg.norm(rotation[:,2]-[0.,0.,1.])>.004:
        raise ValueError('Unqualified powered fixture tilt/eye height')
    return int(sid),eye,rotation,deck


def cable_path(item):
    sid,eye,rotation,deck=_station(item)
    dock=np.r_[eye[:2],deck]+OFFSET
    # Approximate negative-X stationary P40 socket and P2 port datum.
    start=eye+rotation@[-.044,-.056,-.237]
    finish=dock+[.132,-.04,.055]

    def spline(bow,samples=1000):
        controls=np.vstack((start,start+rotation@[0.,-.065,0.],
            [eye[0]-.20,eye[1]-.17,start[2]-.06],
            [eye[0]-bow,eye[1]-.19,deck+.72],
            [eye[0]-.25,eye[1]-.13,deck+.24],
            finish+[.06,0.,.06],finish+[.045,0.,0.],finish))
        chord=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(controls,axis=0),axis=1))]
        curve=CubicSpline(chord,controls,bc_type=((1,rotation@[0.,-1.,0.]),(1,[-1.,0.,0.])))
        points=curve(np.linspace(0.,chord[-1],samples))
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
        return points,arc,curve,chord

    # Route the nominal excess in a smooth sideways bow inside the existing
    # station reservation, without introducing a real cable-support product.
    bow=brentq(lambda b:spline(b)[1][-1]-CABLE_LENGTH,.25,.50,xtol=1.e-10)
    points,arc,curve,chord=spline(bow)
    # Use uniform short segments. End connectors occupy the first and last
    # portion of the modeled 1.8 m cable assembly, not extra cable.
    grid=np.unique(np.r_[np.linspace(0.,arc[-1],221),CONNECTOR_LENGTH,arc[-1]-CONNECTOR_LENGTH])
    line=np.column_stack([np.interp(grid,arc,points[:,i]) for i in range(3)])
    velocity=curve(np.linspace(0.,chord[-1],1000),1)
    acceleration=curve(np.linspace(0.,chord[-1],1000),2)
    curvature=np.linalg.norm(np.cross(velocity,acceleration),axis=1)/np.maximum(
        np.linalg.norm(velocity,axis=1)**3,1.e-9)
    return dict(station=sid,dock=dock,line=line,arc=grid,continuous_length_m=float(arc[-1]),
                meshed_length_m=float(np.linalg.norm(np.diff(line,axis=0),axis=1).sum()),
                min_curve_radius_m=float(1/curvature.max()),bow_m=float(bow),
                socket=start,p2=finish,engineered_route=True,physical_verified=False)


def _tube(points,radius):
    # Parallel-transport frames make a watertight swept surface. Actual
    # circular cable cross section is not published for GEV259.
    tangents=np.gradient(points,axis=0)
    tangents/=np.linalg.norm(tangents,axis=1)[:,None]
    basis=np.array([0.,0.,1.])
    if abs(basis@tangents[0])>.8:
        basis=np.array([1.,0.,0.])
    rings=[]
    sides=12
    angles=np.arange(sides)*2*np.pi/sides
    for point,t in zip(points,tangents):
        basis-=t*(basis@t)
        basis/=np.linalg.norm(basis)
        v=np.cross(t,basis)
        rings.append(point+radius*(np.cos(angles)[:,None]*basis+np.sin(angles)[:,None]*v))
    vertices=np.array(rings).reshape(-1,3)
    faces=[]
    for i in range(len(points)-1):
        for j in range(sides):
            k=(j+1)%sides
            a,b,c,d=i*sides+j,i*sides+k,(i+1)*sides+j,(i+1)*sides+k
            faces.extend(((a,b,c),(b,d,c)))
    for j in range(1,sides-1):
        faces.append((0,j+1,j))
        end=(len(points)-1)*sides
        faces.append((end,end+j,end+j+1))
    mesh=trimesh.Trimesh(vertices=vertices,faces=np.asarray(faces),process=True)
    mesh.fix_normals()
    if not mesh.is_volume:
        raise ValueError('Cable envelope must be a watertight volume')
    return mesh


def station_power_meshes(item):
    state=cable_path(item)
    dock,line,arc=state['dock'],state['line'],state['arc']
    parts=[]
    for name,color,mesh in kit_meshes():
        parts.append((name,color,mesh.copy().apply_translation(dock),'kit'))
    # Keep independent short convex hulls for collision broad phase. Exact
    # triangle surfaces still form the continuous cable envelope.
    lo=int(np.flatnonzero(arc>=CONNECTOR_LENGTH-1e-9)[0])
    hi=int(np.flatnonzero(arc<=arc[-1]-CONNECTOR_LENGTH+1e-9)[-1])
    jacket=line[lo:hi+1]
    for i in range(0,len(jacket)-1,12):
        segment=jacket[i:min(i+13,len(jacket))]
        parts.append((f'GEV259_jacket_{i:03}',(33,35,39),_tube(segment,CABLE_RADIUS),'cable'))
    parts.append(('GEV259_blue_5pin_envelope',(45,105,174),
                  _tube(line[:lo+1],CONNECTOR_RADIUS),'cable'))
    parts.append(('GEV259_red_4pin_envelope',(178,40,34),
                  _tube(line[hi:],CONNECTOR_RADIUS),'cable'))
    return state,parts


def mjcf_parts(layout,*,group=3,contype=1,conaffinity=1):
    """Same physics/virtual-STL contract as p40_gst, with separate kit bodies."""
    layout=list(layout)
    base_assets,base_bodies,files=p40_gst.mjcf_parts(layout,group=group,
                                              contype=contype,conaffinity=conaffinity)
    assets=[base_assets]
    world=ET.fromstring('<parts>'+base_bodies+'</parts>')
    for item in layout:
        state,parts=station_power_meshes(item)
        sid=state['station']
        bodies={}
        for kind in ('kit','cable'):
            bodies[kind]=ET.SubElement(world,'body',name=f'PWR_S{sid:02d}_{kind}',
                                      pos=_v(state['dock']))
        for name,color,mesh,kind in parts:
            key=f'PWR_S{sid:02d}_{name}'
            local=mesh.copy().apply_translation(-state['dock'])
            files[key+'.stl']=trimesh.exchange.stl.export_stl(local)
            assets.append(f'<mesh name="{key}" file="{key}.stl" inertia="shell"/>')
            ET.SubElement(bodies[kind],'geom',name=key,type='mesh',mesh=key,
                group=str(group),contype=str(contype),conaffinity=str(conaffinity),
                rgba=_v(np.r_[np.array(color)/255.,1.]),density='0')
    return ''.join(assets),''.join(ET.tostring(b,encoding='unicode') for b in world),files


def head_meshes():
    """Single nominal complete upright product equivalent, optical pivot origin."""
    eye=np.array([0.,0.,p40_gst.EYE])
    _,parts=station_power_meshes((1,eye,np.eye(3)))
    return p40_gst.head_meshes()+tuple((name,color,(mesh.triangles-eye).astype('<f4'))
                                       for name,color,mesh,_ in parts)


def inspect_seating(model,events=None):
    """Retain raw contacts and allow only checked deck seats and plug joints."""
    from .engine_contacts import contacts
    from .engine_scene import Rays,world_mesh
    if events is None:
        events=contacts(model)
    base=p40_gst_checks.inspect_seating(model,events)
    data=Rays(model).data
    hv,hf=world_mesh(model,data,model.geom('hangar').id)
    tri=hv[hf]
    lo,hi=tri.min(1),tri.max(1)
    mounts=[]
    for i in range(1,model.nbody):
        name=model.body(i).name
        if re.fullmatch('S[0-9]{2}',name):
            mounts.append((int(name[1:]),data.xpos[i].copy(),data.xmat[i].reshape(3,3).copy()))
    if not mounts:
        raise ValueError('No powered scanner fixtures')
    power_seats=[]
    expected={}
    failure=[]
    for mount in mounts:
        state=cable_path(mount)
        sid=state['station']
        deck=state['dock'][2]
        prefix=f'PWR_S{sid:02d}'
        name=prefix+'_GKL271_766784'
        dock_v,_=world_mesh(model,data,model.geom(name).id)
        b,t=dock_v.min(0),dock_v.max(0)
        area=((lo<=t+p40_gst.TOL)&(hi>=b-p40_gst.TOL)).all(1)
        plane=area&(abs(tri[:,:,2]-deck).max(1)<=p40_gst.TOL)
        probe=dock_v[dock_v[:,2]<=b[2]+p40_gst.TOL]
        ok=(abs(b[2]-deck)<=p40_gst.TOL and len(probe)>0 and plane.any()
            and not (area&~plane).any())
        if ok:
            d2,_,_=igl.point_mesh_squared_distance(probe,hv,hf[plane])
            ok=bool(d2.max()<=p40_gst.TOL**2)
        entry=dict(parts=['hangar',name],deck_z_m=float(deck),
                   xyz=state['dock'].tolist(),kind='verified engineering dock seat')
        if ok:
            power_seats.append(entry)
        else:
            failure.append(dict(entry,kind='unverified dock seat'))
        expected[sid]=(state,b,t,ok)
    plug_events=[]
    plug_kinds=set()
    for event in base['collisions']:
        pair=event['parts']
        p=np.asarray(event['xyz'])
        allowed=False
        for sid,(state,b,t,ok) in expected.items():
            prefix=f'PWR_S{sid:02d}'
            dock=prefix+'_GKL271_766784'
            if ok and set(pair)=={'hangar',dock}:
                allowed=(abs(p[2]-state['dock'][2])<=p40_gst.TOL and
                         (p>=b-p40_gst.TOL).all() and (p<=t+p40_gst.TOL).all())
            for tag,plug,other,center in (
                ('blue',prefix+'_GEV259_blue_5pin_envelope',
                 {f'S{sid:02d}_chassis',f'S{sid:02d}_rubber',f'S{sid:02d}_metal'},state['socket']),
                ('red',prefix+'_GEV259_red_4pin_envelope',
                 {dock,prefix+'_GKL271_jack0'},state['p2'])):
                if plug in pair and pair[1-pair.index(plug)] in other and np.linalg.norm(p-center)<=.016:
                    allowed=True
                    plug_kinds.add((sid,tag))
                    plug_events.append(dict(event,kind='assumed stock plug mating envelope',
                                            connector=tag,station=sid,physical_fit_verified=False))
            if allowed:
                break
        if not allowed:
            failure.append(event)
    for sid in expected:
        for tag in ('blue','red'):
            if (sid,tag) not in plug_kinds:
                failure.append(dict(station=sid,connector=tag,kind='missing engineering connector seating witness'))
    return dict(raw_events=events,planned_seating=base['planned_seating'],
                power_seating=power_seats,connector_interfaces=plug_events,
                verified=not failure and len(power_seats)==len(mounts) and
                    len(base['planned_seating'])==3*len(mounts),
                collisions=failure,physical_fit_verified=False,scope='engineering model only',
                inventory=inventory(mounts))


@lru_cache(maxsize=128)
def _mask_route(eye_key,rotation_key):
    eye=np.array(eye_key)
    rotation=np.array(rotation_key).reshape(3,3)
    # A pose estimate can be outside the mechanical installation tolerance.
    # Use the known nominal upright deck and expand the rejection margin by
    # estimated rotation/height displacement; never query simulation truth.
    deck=min(p40_gst.DECK_LEVELS,key=lambda z:abs(eye[2]-p40_gst.EYE-z))
    nominal=np.r_[eye[:2],deck+p40_gst.EYE]
    delta=abs(eye[2]-nominal[2])+.25*np.linalg.norm(rotation-np.eye(3),ord=2)
    state=cable_path((1,nominal,np.eye(3)))
    line=state['line']
    dock=state['dock']
    return dock,line.min(0),line.max(0),cKDTree(line),delta


def keep_measured(xyz,estimated_eyes,margin_m,estimated_rotations=None):
    """Known-equipment rejection using estimated, never simulated, eye poses."""
    keep=p40_gst_checks.keep_measured(xyz,estimated_eyes,margin_m)
    eyes=np.asarray(estimated_eyes,float)
    rotations=[np.eye(3)]*len(eyes) if estimated_rotations is None else estimated_rotations
    if len(rotations)!=len(eyes):
        raise ValueError('Rotation count mismatch')
    pts=np.asarray(xyz)
    for eye,rotation in zip(eyes,rotations):
        rot=np.asarray(rotation,float)
        if rot.shape!=(3,3) or not np.isfinite(rot).all():
            raise ValueError('Expected estimated 3x3 orientation')
        dock,line_low,line_high,tree,delta=_mask_route(tuple(eye),tuple(rot.ravel()))
        margin=margin_m+delta
        low=np.minimum(dock+[-.132,-.0635,0.],line_low)-margin-.012
        high=np.maximum(dock+[.132,.071,.142],line_high)+margin+.012
        ids=np.flatnonzero(keep&((pts>=low)&(pts<=high)).all(1))
        if not len(ids):
            continue
        local=pts[ids]-dock
        kit=((local>=np.array([-.132,-.0635,0.])-margin)&
             (local<=np.array([.132,.071,.142])+margin)).all(1)
        radius=max(CABLE_RADIUS,CONNECTOR_RADIUS)+margin+.005
        cable=tree.query(pts[ids],distance_upper_bound=radius)[0]<np.inf
        keep[ids[kit|cable]]=False
    return keep


def inventory(layout):
    ids=[_station(item)[0] for item in layout]
    if len(ids)!=len(set(ids)):
        raise ValueError('Duplicate power kit station')
    n=len(ids)
    return dict(stations=ids,counts={'P40_827494':n,'GDF323_777970':n,
                 'GST120_9_667301':n,'GST4_332200':n,'GEB271_766783':n,
                 'GKL271_766784':n,'GEV259_789617':n,'GEV225_767652_off_mission':n,
                 'GEB242_793975':2*n},fixed_perception=n,reserved_rover_perception=5,
                source=GEOMETRY_SOURCE,model_kind='manufacturer-dimensioned engineering equivalent',
                nominal_length_m=CABLE_LENGTH,cable_envelope_radius_m=CABLE_RADIUS,
                connector_envelope_radius_m=CONNECTOR_RADIUS,clip_attachment_used=False,
                physical_dispatch=False,physical_gaps=['Cable OD/allowed bend and strain relief',
                    'P40/P2 connector datum','Dock engagement/actual casing details',
                    'Secured slack and delivered clip dimensions','Deck access and physical commissioning'])
