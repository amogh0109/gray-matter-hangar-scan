"""Bake Collada instance transforms and retain the arm's URDF joint chain."""
from pathlib import Path
import json
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

OUT=Path(__file__).resolve().parents[1]/'public/mobile'

def geometry(filename):
    root=ET.parse(OUT/filename)
    for el in root.iter(): el.tag=el.tag.split('}')[-1]
    assert root.find('.//up_axis').text=='Z_UP'
    factor=float(root.find('.//unit').get('meter'))
    nodes={'#'+node.get('id'):node for node in root.iter('node') if node.get('id')}
    shapes={}
    for g in root.iter('geometry'):
        mesh=g.find('mesh')
        src=mesh.find('vertices/input[@semantic="POSITION"]').get('source')[1:]
        pts=np.fromstring(mesh.find(f'source[@id="{src}"]/float_array').text,sep=' ').reshape(-1,3)
        faces=[]
        for block in mesh:
            if block.tag not in ['polygons','triangles']: continue
            stride=1+max(int(entry.get('offset',0)) for entry in block.findall('input'))
            index=int(block.find('input[@semantic="VERTEX"]').get('offset','0'))
            if block.tag=='polygons':
                assert len(block.findall('p'))==int(block.get('count'))
                tris=[]
                for p in block.findall('p'):
                    ids=list(map(int,p.text.split()[index::stride]))
                    for j in range(1,len(ids)-1): tris.append((ids[0],ids[j],ids[j+1]))
                faces.append(np.asarray(tris,dtype=int).reshape(-1,3))
                continue
            ints=np.fromstring(' '.join(p.text for p in block.findall('p')),sep=' ',dtype=int)
            f=ints[index::stride].reshape(-1,3)
            assert len(f)==int(block.get('count'))
            faces.append(f)
        shapes['#'+g.get('id')]=(pts,np.concatenate(faces))
    chunks=[]
    def walk(node,parent):
        m=node.find('matrix')
        mat=parent if m is None else parent@np.fromstring(m.text,sep=' ').reshape(4,4)
        for child in node:
            if child.tag=='node': walk(child,mat)
            if child.tag=='instance_node': walk(nodes[child.get('url')],mat)
            if child.tag=='instance_geometry':
                xyz,faces=shapes[child.get('url')]
                chunks.append(((xyz@mat[:3,:3].T+mat[:3,3])*factor,faces))
    walk(root.find('.//visual_scene'),np.eye(4))
    return chunks

def values(el,key):
    return [float(t) for t in el.get(key).split()]

def convert():
    robot=ET.parse(OUT/'mycobot_280_pi.urdf')
    specs=[]
    for i,link in enumerate(robot.findall('link')):
        origin=link.find('visual/origin')
        fname=link.find('visual/geometry/mesh').get('filename').split('/')[-1]
        spec=dict(name=link.get('name'),file=fname,offset=values(origin,'xyz'),orient=values(origin,'rpy'))
        if i:
            joint=robot.findall('joint')[i-1]
            assert joint.find('parent').get('link')==specs[-1]['name']
            assert joint.find('child').get('link')==link.get('name')
            if joint.get('type')=='revolute':
                assert values(joint.find('axis'),'xyz')==[0.,0.,1.]
                spec.update(xyz=values(joint.find('origin'),'xyz'),rpy=values(joint.find('origin'),'rpy'),
                            limits=[float(joint.find('limit').get(k)) for k in ['lower','upper']])
        specs.append(spec)
    agv=ET.parse(OUT/'myAGV.urdf')
    base=[dict(name=t.get('name'),file=t.find('visual/geometry/mesh').get('filename').split('/')[-1],
               offset=[0,0,0],orient=[0,0,0]) for t in agv.findall('link')]
    with (OUT/'parts.bin').open('wb') as fp:
        for spec in base+specs:
            chunks=geometry(spec['file'])
            vs=[];fs=[];n=0
            for vert,faces in chunks:
                vs.append(vert)
                fs.append(faces+n)
                n+=len(vert)
            vertices=np.concatenate(vs)@Rotation.from_euler('xyz',spec['orient']).as_matrix().T+spec['offset']
            triangles=np.concatenate(fs)
            spec.update(vertices=n,indices=int(triangles.size))
            print(spec['file'],n,vertices.min(0).round(4),vertices.max(0).round(4))
            vertices.astype('<f4').tofile(fp)
            triangles.astype('<u4').tofile(fp)
    (OUT/'parts.json').write_text(json.dumps(dict(base=base,arm=specs),indent=2))

if __name__=='__main__':convert()
