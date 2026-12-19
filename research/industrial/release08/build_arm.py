"""Recreate the release 08 UR12e description locally from pinned upstream files.
Run with isolated xacro, pycollada and trimesh, explicit external scratch.
"""
import argparse
import concurrent.futures
import hashlib
import json
from pathlib import Path
from urllib.request import urlopen
import xml.etree.ElementTree as ET

import collada
import numpy as np
import trimesh
import xacro

UPSTREAM = 'https://raw.githubusercontent.com/UniversalRobots/Universal_Robots_ROS2_Description/d2d53bb3dd80ff343852c01464474fd2aee18453/'
FILES = ["urdf/ur.urdf.xacro", "urdf/ur_macro.xacro", "urdf/inc/ur_common.xacro"]
FILES += ["config/ur12e/" + n + ".yaml" for n in
          ("default_kinematics", "joint_limits", "physical_parameters", "visual_parameters")]
FILES += ["meshes/ur10e/" + kind + "/" + n + suffix
          for kind,suffix in (('collision','.stl'),('visual','.dae'))
          for n in ("base","shoulder","upperarm","forearm","wrist1","wrist2","wrist3")]
FILES += ['LICENSE','README.md']

def build(work,dest):
    vendor = work / 'vendor'
    def obtain(f):
        path = vendor / f
        path.parent.mkdir(parents=True, exist_ok=True)
        if not path.exists():
            raw = urlopen(UPSTREAM + f, timeout=30).read()
            path.write_bytes(raw)
        return f, hashlib.sha256(path.read_bytes()).hexdigest()
    with concurrent.futures.ThreadPoolExecutor(3) as pool:
        hashes = dict(pool.map(obtain, FILES))
    for f in FILES[:3]:
        path = work / f
        path.parent.mkdir(parents=True, exist_ok=True)
        s = (vendor / f).read_text().replace("$(find ur_description)/urdf", work.as_posix()+"/urdf")
        path.write_text(s.replace("$(find ur_description)",vendor.as_posix()))
    tree = ET.fromstring(xacro.process_file(str(work/FILES[0]),
                        mappings={'ur_type':'ur12e','name':'ur12e'}).toxml())
    dest.mkdir(parents=True, exist_ok=True)
    (dest/'LICENSE').write_bytes((vendor/'LICENSE').read_bytes())
    for node in tree.findall('.//mesh'):
        f = node.get('filename').split('package://ur_description/')[-1]
        assert f in FILES
        mesh = vendor/f
        if mesh.suffix == '.stl':
            node.set('filename',mesh.name)
            (dest/mesh.name).write_bytes(mesh.read_bytes())
    for link in tree.findall('link'):
        visual=link.find('visual')
        if visual is None:
            continue
        source=vendor/visual.find('./geometry/mesh').get('filename').split('package://ur_description/')[-1]
        scene=collada.Collada(str(source))
        print(source.stem,scene.assetInfo.upaxis,scene.assetInfo.unitmeter)
        assert scene.assetInfo.unitmeter in (1.,None)
        groups={}
        for obj in scene.scene.objects('geometry'):
            for part in obj.primitives():
                if hasattr(part,'triangleset'):
                    part=part.triangleset()
                if isinstance(part,collada.lineset.BoundLineSet) or not len(part.vertex_index):
                    continue
                # Unassigned DAE material has no diffuse colour, display grey.
                color=tuple(part.material.effect.diffuse[:3]) if part.material else (.55,)*3
                groups.setdefault(color,[]).append(trimesh.Trimesh(
                    vertices=part.vertex,faces=part.vertex_index,process=False))
        link.remove(visual)
        pieces=[]
        for index,(color,items) in enumerate(groups.items()):
            name=source.stem+'_vis'+str(index)+'.stl'
            combined=trimesh.util.concatenate(items)
            pieces.append(combined)
            combined.export(str(dest/name))
            new=ET.SubElement(link,'visual')
            new.append(visual.find('origin'))
            ET.SubElement(ET.SubElement(new,'geometry'),'mesh',filename=name)
            ET.SubElement(ET.SubElement(new,'material',name=name),'color',
                rgba=' '.join(str(float(x)) for x in (*color,1)))
        merged=trimesh.util.concatenate(pieces)
        col=trimesh.load(dest/link.find('collision/geometry/mesh').get('filename'),process=False)
        assert np.max(np.abs(merged.bounds-col.bounds)) < .003
        print(len(merged.faces),'faces',len(groups),'materials',merged.bounds.round(4),col.bounds.round(4))
    ET.indent(tree)
    ET.ElementTree(tree).write(str(dest/'ur12e.urdf'),encoding='utf-8',xml_declaration=True)
    (dest/'origin.json').write_text(json.dumps({'source':UPSTREAM,'sha256':hashes},indent=2)+'\n')
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('scratch',type=Path)
    p.add_argument('dest',type=Path)
    a=p.parse_args()
    build(a.scratch.resolve(),a.dest.resolve())
