"""Read-only world XYZ reconstruction from retained native rows and measured fits."""
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np

from .native import project,EVIDENCE
from .r08_calibration import transform
from .merged_stream import header,inspect


def retained_path(root,span):
    root=Path(root).resolve()
    if span['retained']!=f"evidence/S{span['id']:02}.bin":
        raise ValueError('Unrecognized retained file')
    if span.get('secondary',False):
        if root.drive.upper()!='D:' or root.parent.parent!=Path('D:/GrayMatter-runs'):
            raise ValueError('Unrecognized local paired volume')
        root=Path('F:/',*root.parts[1:])
    return root/span['retained']


def load(folder):
    root=Path(folder)
    report=json.loads((root/'run.json').read_bytes())
    if not report.get('compact') or [p['sequence'] for p in report['passes']]!=[0,1]:
        raise ValueError('Not compact R08 evidence')
    return report


def _spans(folder,report):
    off=0
    for group in report['passes']:
        root=Path(folder).parent/f"pass{group['sequence']}"
        for span in group['stations']:
            sid=span['id']
            src=f'evidence/S{sid:02}'
            if (span['offset']!=off or span['retained']!=src+'.bin' or
                    span['evidence']!=src+'.npz' or retained_path(root,span).stat().st_size!=8*span['points']):
                raise ValueError('Compact span metadata')
            yield root,span
            off+=span['points']
    if off!=report['points']:
        raise ValueError('Unexpected compact length')


def _projection(root,span):
    path=root/span['evidence']
    with path.open('rb') as f:
        if hashlib.file_digest(f,'sha256').hexdigest()!=span['fit']['measurement_sha256']:
            raise ValueError('Changed navigation evidence')
    with np.load(path,allow_pickle=False) as z:
        a,e=z['full_azimuth'],z['full_elevation']
        pose=SimpleNamespace(origin=z['origin'],rotation=z['rotation'])
    tables=np.cos(a),np.sin(a),np.cos(e),np.sin(e)
    def emit(rows):
        ids=rows['ray_index']
        z=rows['range_m']
        if (not np.isfinite(z).all() or np.any((z<.4)|(z>120.)) or np.any(ids>=len(a)*len(e))):
            raise ValueError('Invalid measurement record')
        return transform(project(tables,ids,z,pose),span['fit'])
    return emit


def iter_xyz(folder,chunk=500000):
    """Full checked reconstruction in station order, never cross station boundaries."""
    if not 1<=chunk<=4000000:
        raise ValueError('Unsafe tile size')
    report=load(folder)
    for root,span in _spans(folder,report):
        emit=_projection(root,span)
        raw_hash=hashlib.sha256()
        xyz_hash=hashlib.sha256()
        previous=-1
        with retained_path(root,span).open('rb') as f:
            for i in range(0,span['points'],chunk):
                n=min(chunk,span['points']-i)
                rec=np.fromfile(f,EVIDENCE,count=n)
                ids=rec['ray_index']
                if len(rec)!=n or int(ids[0])<=previous or np.any(ids[1:]<=ids[:-1]):
                    raise ValueError('Corrupt measurement order')
                previous=int(ids[-1])
                raw_hash.update(rec)
                xyz=emit(rec)
                xyz_hash.update(xyz)
                yield xyz
        if (raw_hash.hexdigest()!=span['measured_sha256'] or
                xyz_hash.hexdigest()!=span['xyz_sha256']):
            raise ValueError('Changed range data or projection')


def take_xyz(folder,rows):
    """Exact retrieval after validating complete spans with iter_xyz."""
    rows=np.asarray(rows,dtype=np.int64)
    report=load(folder)
    if rows.ndim!=1 or np.any(rows<0) or np.any(rows>=report['points']):
        raise ValueError('Invalid measured row')
    result=np.empty((len(rows),3),'<f4')
    for root,span in _spans(folder,report):
        where=np.flatnonzero((rows>=span['offset'])&(rows<span['offset']+span['points']))
        if len(where):
            mm=np.memmap(retained_path(root,span),dtype=EVIDENCE,mode='r')
            block=mm[rows[where]-span['offset']].copy()
            del mm
            result[where]=_projection(root,span)(block)
    return result


def iter_ply(folder,mobile=False):
    """Bounded standard XYZ PLY bytes, with an optional measured wrist suffix."""
    folder=Path(folder)
    total=load(folder)['points']
    if mobile:
        with (folder/'mobile.ply').open('rb') as f:
            n,offset=inspect(f)
        total+=n
    yield header(total)
    for xyz in iter_xyz(folder):
        yield xyz.tobytes()
    if mobile:
        with (folder/'mobile.ply').open('rb') as f:
            f.seek(offset)
            while b:=f.read(4*1024**2):
                yield b


def receipt(folder,mobile=False):
    digest=hashlib.sha256()
    size=0
    for block in iter_ply(folder,mobile):
        digest.update(block)
        size+=len(block)
    return {'sha256':digest.hexdigest(),'bytes':size}
