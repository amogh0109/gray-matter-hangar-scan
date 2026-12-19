"""Leica ScanStation P40 equivalent outer model, optical pivot at local origin.
Manual UM v2 pp.43,128-132, installation photos and limitations in mobile-tls.md.
Dimensions are mm during construction, exposed interfaces use metres.
No source artwork, scanner data, geometry of survey objects or project scene here.
"""
from functools import lru_cache
from pathlib import Path

import numpy as np
import trimesh as tm

PALETTE = dict(panels=(223,224,218), chassis=(50,53,59), rubber=(26,28,33),
               metal=(148,153,158), glass=(10,41,86), display=(58,90,105),
               safety=(242,166,28), indicator=(209,39,39))


def _build():
    parts = {k:[] for k in PALETTE}

    def place(name, mesh):
        parts[name].append(mesh)

    def loft(name, levels, axis=2, segments=3):
        # Rounded, tapered, non-parallel sections of the outer casting.
        points=[]
        for height, u, v, w, d, bevel in levels:
            for j, (a,b) in enumerate(((1,1),(-1,1),(-1,-1),(1,-1))):
                for t in np.linspace(j*np.pi/2,(j+1)*np.pi/2,segments+1):
                    p=[u+a*(w/2-bevel)+bevel*np.cos(t), v+b*(d/2-bevel)+bevel*np.sin(t)]
                    p.insert(axis,height)
                    points.append(p)
        place(name,tm.convex.convex_hull(np.array(points)))

    def disc(name,center,r,depth,axis=2,n=20):
        mesh=tm.creation.cylinder(radius=r,height=depth,sections=n)
        if axis!=2:
            mesh.apply_transform(tm.geometry.align_vectors([0,0,1],np.eye(3)[axis]))
        mesh.apply_translation(center)
        place(name,mesh)

    def slab(name,center,w,d,h,r=1.5,axis=2):
        p=list(center)
        z=p.pop(axis)
        loft(name,[(z-h/2,*p,w,d,r),(z+h/2,*p,w,d,r)],axis,2)

    def rod(name,a,b,r,n=10):
        place(name,tm.creation.cylinder(radius=r,sections=n,segment=np.array([a,b])))

    # Bearing, annular foot and paired power/data sockets.
    for level,r,depth,color in [(-245,55,10,'rubber'),(-237,63,7,'metal'),
                                 (-232,67,6,'chassis'),(-226,64,7,'rubber')]:
        disc(color,(0,0,level),r,depth,n=40)
    for s in (-1,1):
        disc('metal',(s*44,-47,-237),10,14,1)
        disc('rubber',(s*44,-55,-237),7,2,1)
        disc('metal',(s*44,-56,-237),3,1.5,1)

    # Tapered central bridge ends below the mirror. Instrument level in recess.
    loft('chassis',[(-226,0,0,155,166,28),(-208,0,0,161,180,26),
                    (-101,0,0,112,133,18),(-92,0,0,104,112,20)])
    disc('rubber',(0,-33,-92),15,4)
    disc('metal',(0,-33,-89),11,2)
    disc('display',(0,-33,-87.5),7,1.5)
    for s in (-1,1):
        # Two inclined inner stanchions. Middle mirror unobstructed from above.
        loft('chassis',[(-225,s*66,0,37,205,5),(-219,s*64,0,42,217,6),
                        (-92,s*56,0,45,206,7),(58,s*47,0,39,154,5),
                        (66,s*47,0,34,145,5)])
        disc('rubber',(s*31,0,0),48,8,0,32)
        disc('metal',(s*27,0,0),35,3,0,32)
        disc('chassis',(s*24,0,0),29,4,0,32)
        # Outer ivory covers taper toward the sloped crown.
        loft('panels',[(-222,s*126,0,80,207,6),(-216,s*126,0,93,226,6),
                       (-110,s*123,0,99,229,7),(31,s*114,0,96,171,6),
                       (55,s*111,0,93,154,5),(64,s*75,0,20,145,4)])
        loft('chassis',[(-226,s*126,0,80,202,6),(-222,s*126,0,93,215,6),
                        (-216,s*126,0,92,224,6)])
        # Twin battery doors with retained latches on each outer flank.
        for side in (-1,1):
            slab('rubber',(s*172,side*78,-165),65,91,3,5,0)
            slab('panels',(s*174,side*78,-165),62,88,3,4,0)
            disc('chassis',(s*176,side*76,-162),9,6,0,12)
            slab('metal',(s*178,side*76,-162),3,13,2,1,0)
            # Two countersunk fastener channels on the front/back panels.
            for z,y0,y1 in [(0,94,91),(-104,113.25,113)]:
                x0=89 if z==0 else 101
                x1=157 if z==0 else 169
                rod('metal',(s*x0,side*y0,z),(s*x1,side*y1,z),3.7)
                disc('chassis',(s*x0,side*(y0+3),z),3.3,3.5,1,12)
                disc('metal',(s*x0,side*(y0+5),z),1.8,1.5,1,6)
        # Tapered handle shoulders, caps and retaining screws.
        loft('chassis',[(62,s*66,0,48,61,6),(74,s*68,0,36,51,6),
                        (94,s*65,0,17,44,6),(126,s*59,0,16,43,6)])
        disc('rubber',(s*65,-27,75),6,4,1,12)
        disc('metal',(s*65,-30,75),3,2,1,8)
        loft('rubber',[(120,s*59,0,15,42,6),(134,s*55,0,19,42,7),
                       (142,s*47,0,19,40,8)])
        # Thin raised seam at top of each casing.
        rod('metal',(s*89,-73,62),(s*89,73,62),1.8)
    loft('rubber',[(128,0,0,99,38,9),(133,0,0,113,44,8),
                   (142,0,0,101,42,10),(145,0,0,85,32,10)])
    # Camera and rotating laser head. Keep this part at one illustrated phase.
    disc('rubber',(0,0,0),26,50,0,32)
    disc('chassis',(0,-23,0),19,9,1,16)
    disc('glass',(0,-28,0),16,4,1,8)
    disc('glass',(0,25,0),12,4,1,24)
    disc('metal',(0,28,0),5,2,1,12)
    # Telescoping radio aerial, laser-warning triangle and status dot.
    loft('rubber',[(51,132,0,14,14,6),(70,132,0,12,12,5),(95,132,0,6,6,2)])
    disc('rubber',(132,0,98),3,9)
    disc('safety',(-49,-92,4),7,2,1,3)
    disc('indicator',(-162,-112,-192),3,5,1,12)
    # Side-mounted operator touchscreen, buttons, stylus, speaker, cover.
    slab('chassis',(173,0,-166),89,96,5,5,0)
    slab('rubber',(176,0,-163),84,68,3,4,0)
    slab('display',(178,0,-163),76,60,2,3,0)
    rod('metal',(176,-36,-204),(176,36,-204),2.3)
    disc('indicator',(176,57,-133),5,4,0,16)
    for i in range(4):
        slab('chassis',(176,57,-188+i*3),17,1.5,2,.5,0)
    for name, meshes in parts.items():
        mesh=tm.util.concatenate(meshes)
        mesh.apply_scale(.001)
        mesh.visual.face_colors=(*PALETTE[name],255)
        yield name,mesh


@lru_cache(maxsize=1)
def head_meshes():
    """Return the same part/RGB/float32 triangle interface as rebuild.fixed_mesh."""
    result=[]
    for name,mesh in _build():
        v=mesh.triangles.astype('<f4')
        v.flags.writeable=False
        result.append((name,PALETTE[name],v))
    return tuple(result)


if __name__=='__main__':
    scene=tm.Scene()
    for name,mesh in _build():
        assert mesh.is_volume and mesh.is_watertight, name
        scene.add_geometry(mesh,geom_name=name,node_name=name)
    print('bounds',scene.bounds)
    assert np.allclose(scene.extents,[.358,.238,.395],atol=.00001)
    path=Path(__file__).with_name('p40.glb')
    path.write_bytes(scene.export(file_type='glb'))
    reread=tm.load_scene(path)
    assert np.allclose(scene.bounds,reread.bounds)
    print('parts, faces, bytes',len(reread.geometry),sum(len(m.faces) for m in reread.geometry.values()),path.stat().st_size)


def mjcf_parts(layout, *, group=3, contype=1, conaffinity=1):
    """Asset XML, body XML, virtual STLs. Input station dicts or rig() triples."""
    from scipy.spatial.transform import Rotation
    meshes=head_meshes()
    assets, bodies, files=[], [], {}
    for part, _, tri in meshes:
        key='p40_'+part
        files[key+'.stl']=tm.exchange.stl.export_stl(tm.Trimesh(
            vertices=tri.reshape(-1,3),faces=np.arange(3*len(tri)).reshape(-1,3),process=False))
        assets.append(f'<mesh name="{key}" file="{key}.stl" inertia="shell"/>')
    for station in layout:
        if isinstance(station,dict):
            sid, xyz=station['id'],station['xyz']
            if station.get('inverted',False):
                raise ValueError('No verified inverted fixture in P40 trial')
            quat=(1,0,0,0)
        else:
            sid, xyz, rotation=station
            quat=Rotation.from_matrix(rotation).as_quat(scalar_first=True)
        name=f'S{sid:02d}'
        pos=' '.join(map(str,xyz))
        rot=' '.join(map(str,quat))
        bodies.append(f'<body name="{name}" pos="{pos}" quat="{rot}">')
        for part,rgb,_ in meshes:
            color=' '.join(f'{v/255:.6f}' for v in rgb)
            bodies.append(f'<geom name="{name}_{part}" type="mesh" mesh="p40_{part}" '
                          f'rgba="{color} 1" group="{group}" contype="{contype}" '
                          f'conaffinity="{conaffinity}" density="0"/>')
        bodies.append('</body>')
    return ''.join(assets),''.join(bodies),files


def add_scanners(root, placements, **kwargs):
    """Append P40 meshes to an existing MJCF ElementTree root."""
    import xml.etree.ElementTree as ET
    meshes, bodies, files=mjcf_parts(placements,**kwargs)
    for tag,children in [('asset',meshes),('worldbody',bodies)]:
        section=root.find(tag)
        if section is None:
            section=ET.SubElement(root,tag)
        section.extend(ET.fromstring(f'<parts>{children}</parts>'))
    return files
