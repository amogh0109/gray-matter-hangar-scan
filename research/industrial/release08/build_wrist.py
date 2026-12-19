"""Offline build only. Supply a local folder containing manufacturer's cam.stp and mount.stp.
Use cadquery-ocp-novtk 8.0.1.1.0, fast-simplification 0.2.0 and project trimesh.
"""
import hashlib
import sys
from pathlib import Path
import numpy as np
import trimesh
from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
import fast_simplification

DEST = Path(__file__).resolve().parents[3] / 'rebuild' / 'r08_wrist'
SOURCES = {
    'cam': ('73b6d3a5105b69889ed0a3248ccef5364f363ccb7e574b00f94d571591a0afc2','mr130',32000),
    'mount': ('bb663b839202c78d2b369d216325bf3495605ac5041638c68bc3ca07cc9545ca','oa111',18000),
}


def convert(src,name,count):
    # Keep factory coordinates. Scale and seat in MJCF only.
    ref=trimesh.load(src,force='mesh')
    v,f=fast_simplification.simplify(ref.vertices.copy(),ref.faces.copy(),target_count=count,agg=5.)
    m=trimesh.Trimesh(v,f,process=True)
    m.update_faces(m.nondegenerate_faces())
    m.remove_unreferenced_vertices()
    if not np.isfinite(m.vertices).all() or abs(ref.bounds-m.bounds).max()>.2:
        raise ValueError('Envelope changed')
    DEST.mkdir(exist_ok=True)
    dst=DEST/(name+'.stl')
    m.export(dst)
    print(name,len(ref.faces),len(m.faces),m.bounds,hashlib.sha256(dst.read_bytes()).hexdigest())


def build(root):
    for src,(digest,name,count) in SOURCES.items():
        p=root/(src+'.stp')
        if hashlib.sha256(p.read_bytes()).hexdigest()!=digest:
            raise ValueError('Changed CAD input')
        reader=STEPControl_Reader()
        reader.ReadFile(str(p))
        reader.TransferRoots()
        s=reader.OneShape()
        exp=TopExp_Explorer(s,TopAbs_SOLID)
        parts=[]
        while exp.More():
            parts.append(exp.Current())
            exp.Next()
        if src=='cam':
            # Solids 1–4 are FOV construction and focus markers. Never physical.
            if len(parts)!=5:
                raise ValueError('MR130 solid order changed')
            s=parts[0]
        elif len(parts)!=3:
            raise ValueError('OA111 assembly changed')
        triangulation=BRepMesh_IncrementalMesh(s,.08,False,.23,False)
        writer=StlAPI_Writer()
        writer.ASCIIMode=False
        raw=root/(src+'.stl')
        if not triangulation.IsDone() or not writer.Write(s,str(raw)):
            raise ValueError('Tessellation failed')
        convert(raw,name,count)


if __name__=='__main__':
    build(Path(sys.argv[1]))
