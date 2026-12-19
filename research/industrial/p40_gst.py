"""Optional Leica P40 on GDF323 / GST120-9 / GST4. Separate physical trial.
Do not load for historical head-only layouts. Read p40-gst.md before integration.
Coordinates are millimetres inside _support(), metres externally. Optical pivot = 0.
"""
from functools import lru_cache
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import trimesh as tm
from scipy.spatial.transform import Rotation
from . import p40_mesh

EYE=1.650
DECK_LEVELS=(0.,6.,12.)
PAD_RADIUS=.484
TOL=2.e-6
SHADE={'paint':(224,60,42),'beech':(241,181,37),'alloy':(176,184,189),
       'black':(38,42,43),'lock':(55,56,59),'steel':(88,89,84)}


def _support():
    """Full metal star, pads, adjusting leg assemblies and black leveling base.
    Separate hulls per limb to keep real openings for contacts and rays.
    """
    def disk(radius,z0,z1,xy=(0.,0.),n=24):
        return tm.creation.cylinder(radius=radius,height=z1-z0,sections=n).apply_translation([*xy,(z0+z1)/2])

    def bar(p,q,r,n=12):
        return tm.creation.cylinder(radius=r,segment=np.array([p,q]),sections=n)

    def tapered(p,q,u,v,w,b,t,end_w=None):
        # Rounded rectangular stock, centered at p,q with transverse directions u,v.
        verts=[]
        for x,d in ((p,w),(q,w if end_w is None else end_w)):
            for i,(a,c) in enumerate(((1,1),(-1,1),(-1,-1),(1,-1))):
                for angle in np.linspace(i*np.pi/2,(i+1)*np.pi/2,3):
                    verts.append(x+u*(a*(d*.5-t)+t*np.cos(angle))+v*(c*(b*.5-t)+t*np.sin(angle)))
        return tm.convex.convex_hull(np.array(verts))

    def part(key,color,items):
        mesh=tm.util.concatenate(items)
        mesh.apply_translation((0.,0.,-EYE*1000))
        mesh.apply_scale(.001)
        return key,SHADE[color],mesh

    # Leveling screws occupy the small differential between a plumb base and head.
    # Contact surfaces are nominal, socket engagement and trim are approximations.
    base=[disk(61,1325,1336),disk(55,1336,1341),disk(41,1341,1379),
          disk(58,1374,1396),disk(53,1396,1405)]
    crown=[disk(92,1304,1325),disk(84,1287,1305),disk(25,1255,1290)]
    hub=[disk(35,6,19),disk(23,19,24)]
    for j in range(3):
        a=j*2*np.pi/3
        out=np.array([np.cos(a),np.sin(a),0.])
        across=np.array([-np.sin(a),np.cos(a),0.])
        up=np.array([0.,0.,1.])
        def x(r,z,y=0.):
            return out*r+up*z+across*y
        for r,z0,z1 in [(12,1335,1380),(18,1345,1361),(15,1361,1366)]:
            base.append(disk(r,z0,z1,xy=out[:2]*48,n=16))
        crown.append(bar(x(71,1288,-59),x(71,1288,59),18))
        hub.append(disk(4,18,23,xy=out[:2]*26,n=8))
        # GST4 1020 mm diameter. Outer retention cup at 484+26 mm.
        arms=[tapered(x(14,12),x(484,12),across,up,34,10,2),
              disk(25,7,18,xy=484*out[:2]),disk(12,17,24,xy=484*out[:2])]
        for w in (-1,1):
            arms.append(tapered(x(25,17,15*w),x(466,17,15*w),across,up,3,9,1))
        yield part(f'GST4_arm{j}','alloy',arms)
        shoe=disk(26,0,8,xy=484*out[:2])
        yield part(f'GST4_pad{j}','black',[shoe])
        # Two external beech rails straddle the sliding inner member.
        bottom=x(484,19)
        top=x(71,1288)
        v=top-bottom
        length=np.linalg.norm(v)
        axis=v/length
        normal=np.cross(across,axis)
        clamp=top-825*axis
        rails=[tapered(bottom+58*axis,top-415*axis,across,normal,36,34,4,40)]
        for w in (-1,1):
            offset=w*35*across
            rails.append(tapered(clamp-12*axis+offset,top+offset,across,normal,24,32,4,28))
        yield part(f'GST120_rails{j}','beech',rails)
        metal=[tapered(clamp-24*axis,clamp+24*axis,across,normal,106,47,5),
               tapered(top-54*axis,top+4*axis,across,normal,110,46,6),
               tapered(bottom+12*axis,bottom+105*axis,across,normal,22,35,4,43),
               tapered(bottom+40*axis,bottom+40*axis+normal*52,across,axis,38,12,3)]
        yield part(f'GST120_fittings{j}','paint',metal)
        fittings=[bar(bottom-1*axis,bottom+29*axis,7),bar(clamp+47*across,clamp+71*across,8),
                  bar(clamp+71*across-24*axis,clamp+71*across+24*axis,6),
                  bar(top-61*across,top+61*across,7)]
        for u in (-1,1):
            fittings.append(bar(clamp+u*35*across+20*normal,clamp+u*35*across+26*normal,5,6))
        yield part(f'GST120_fixings{j}','steel',fittings)
    yield part('GDF323','lock',base)
    yield part('GST120_crown','paint',crown)
    yield part('GST4_center','alloy',hub)


@lru_cache(maxsize=1)
def support_meshes():
    result=[]
    for name,rgb,mesh in _support():
        if not mesh.is_volume:
            raise ValueError(name)
        tri=mesh.triangles.astype('<f4')
        tri.flags.writeable=False
        result.append((name,rgb,tri))
    return tuple(result)


def head_meshes():
    """Display in nominal level frame with eye at origin. Includes full support."""
    return p40_mesh.head_meshes()+support_meshes()


def mjcf_parts(layout,*,group=3,contype=1,conaffinity=1):
    """Same contract as p40_mesh. Support is in the parent head body.
    The nominal display assembly uses the level setup. Physical feet are level even
    when each scanner has a different actual head mounting perturbation.
    """
    layout=list(layout)
    assets,bodies,files=p40_mesh.mjcf_parts(layout,group=group,contype=contype,conaffinity=conaffinity)
    root=ET.fromstring('<parts>'+bodies+'</parts>')
    for k,rgb,tri in support_meshes():
        key='leica_'+k
        files[key+'.stl']=tm.exchange.stl.export_stl(tm.Trimesh(
            vertices=tri.reshape(-1,3),faces=np.arange(3*len(tri)).reshape(-1,3),process=False))
        assets+=f'<mesh name="{key}" file="{key}.stl" inertia="shell"/>'
    for body in root:
        origin=np.fromstring(body.get('pos'),sep=' ')
        rot=Rotation.from_quat(np.fromstring(body.get('quat'),sep=' '),scalar_first=True).inv()
        z=min(DECK_LEVELS,key=lambda h:abs(h+EYE-origin[2]))
        if abs(origin[2]-z-EYE)>.0031 or np.linalg.norm(rot.as_rotvec())>.003:
            raise ValueError('Pose exceeds qualified trial setup bounds')
        offset=rot.apply(np.array([0.,0.,z+EYE-origin[2]]))
        for k,rgb,_ in support_meshes():
            ET.SubElement(body,'geom',name=body.get('name')+'_'+k,type='mesh',mesh='leica_'+k,
                          pos=' '.join(map(str,offset)),quat=' '.join(map(str,rot.as_quat(scalar_first=True))),
                          rgba=' '.join(str(c/255.) for c in rgb)+' 1',group=str(group),
                          contype=str(contype),conaffinity=str(conaffinity),density='0')
    return assets,''.join(ET.tostring(b,encoding='unicode') for b in root),files


def add_scanners(root,placements,**kwargs):
    meshes,bodies,files=mjcf_parts(placements,**kwargs)
    for tag,items in [('asset',meshes),('worldbody',bodies)]:
        section=root.find(tag)
        if section is None:
            section=ET.SubElement(root,tag)
        section.extend(ET.fromstring('<parts>'+items+'</parts>'))
    return files


if __name__=='__main__':
    scene=tm.Scene()
    for key,color,tri in head_meshes():
        mesh=tm.Trimesh(vertices=tri.reshape(-1,3),faces=np.arange(3*len(tri)).reshape(-1,3))
        mesh.visual.face_colors=(*color,255)
        scene.add_geometry(mesh,geom_name=key,node_name=key)
    target=Path(__file__).with_name('p40-gst.glb')
    target.write_bytes(scene.export(file_type='glb'))
    assert np.allclose(tm.load_scene(target).bounds,scene.bounds)
    print(scene.bounds,len(scene.geometry),sum(len(m.faces) for m in scene.geometry.values()))
