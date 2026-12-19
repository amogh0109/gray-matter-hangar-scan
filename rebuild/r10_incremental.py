"""Short staged-validation map: reuse sealed fixed support, add every adaptive endpoint."""
import argparse
import hashlib
from pathlib import Path
import shutil
import time
import numpy as np
from scipy.ndimage import convolve
from . import r08_plan as old
from .r08_capture import digest,save,require
from .r08_registration import Reference
from .r09_plan import refine
from .r10_runner import staged_manifest
from .r10_evidence import iter_xyz,take_xyz,read
from .r10_native_store import Records
from .r08_compact import _projection
from .r10_index import prioritize
from .merged_stream import header


def sample_reference(manifest,progress):
    stride=(manifest['points']+11999999)//12000000
    n=(manifest['points']+stride-1)//stride
    out=np.empty((n,3),'<f4')
    total=0
    for span in manifest['spans']:
        rows=np.arange(-span['offset']%stride,span['points'],stride,dtype=np.int64)
        emit=_projection(Path(span.get('calibration_stage',span['stage'])),span)
        with Records(span) as records:
            for i in range(0,len(rows),150000):
                values=emit(records.take(rows[i:i+150000]))
                out[total:total+len(values)]=values
                total+=len(values)
    require(total==n,'Incomplete measured registration view')
    progress(f'Registration sample {n:,} native measured points')
    return out,np.arange(0,manifest['points'],stride,dtype=np.int64),stride


def prepare(source,base,details,out,progress=print):
    """Reconstruct all new detail endpoints and the full deterministic reference sample.

    This is a staged short-validation index, not a substitute for the full
    end-to-end builder or the complete fixed logical PLY digest.
    """
    start=time.monotonic()
    require(not out.exists() and shutil.disk_usage(out.parent).free>(8<<30)+350_000_000,
            'Need exclusive staged map output and reserve')
    manifest=staged_manifest(base,details,source)
    request=read(base/'drive-request.json')
    require(digest(base/'mission.npz')==request['job_files']['mission.npz'],'Changed base navigation map')
    with np.load(base/'mission.npz',allow_pickle=False) as f:
        coarse=dict(f)
    base_n=int(coarse['total'])
    n=manifest['points']
    require(base_n==sum(s['points'] for s in manifest['spans'] if s['kind']=='dome'),'Base map count')
    sample,source_rows,stride=sample_reference(manifest,progress)
    cells=int(np.prod(old.SHAPE3))
    count=np.zeros(cells,np.uint32)
    mask=np.zeros(cells,np.uint32)
    residual=np.full(cells,np.inf,'f4')
    xyz=np.empty((cells,3),'<f4')
    rows=np.full(cells,-1,np.int64)
    indices=np.ravel_multi_index(np.floor((coarse['xyz']+old.OFF)/old.VOXEL).astype(int).T,old.SHAPE3)
    count[indices]=coarse['counts']
    mask[indices]=coarse['sources']
    residual[indices]=coarse['fit_m']
    xyz[indices]=coarse['xyz']
    rows[indices]=coarse['rows']
    occupied=coarse['occupied'].copy()
    additions=[]
    display=[coarse['display']]
    new_spans=[dict(s,offset=s['offset']-base_n) for s in manifest['spans'] if s['kind']=='window']
    for relative,p,s in iter_xyz(dict(manifest,points=n-base_n,spans=new_spans)):
        offset=base_n+relative
        low=p[p[:,2]<=old.STOW_SCREEN]
        if len(low):
            ij=old._grid(low[:,:2])
            valid=((ij>=0)&(ij<old.SHAPE)).all(1)
            occupied[tuple(ij[valid].T)]=True
        k=np.arange(-offset%old.STRIDE,len(p),old.STRIDE)
        q=p[k]
        ij=np.floor((q+old.OFF)/old.VOXEL).astype(np.int64)
        valid=((ij>=0)&(ij<old.SHAPE3)).all(1)
        ids=np.ravel_multi_index(ij[valid].T,old.SHAPE3)
        index,first,freq=np.unique(ids,return_index=True,return_counts=True)
        count[index]+=freq.astype(np.uint32)
        mask[index]|=np.uint32(1<<(s['id']-1))
        residual[index]=np.minimum(residual[index],s['planeRmsM'])
        rows[index]=offset+k[valid][first]
        xyz[index]=q[valid][first]
        additions.append(q[::4][q[::4,2]<5.])
        show=max(1,(n-base_n)//70000)
        display.append(p[-offset%show::show].copy())
        if relative+len(p)==s['offset']+s['points']:
            progress(f'Integrated native detail {s["id"]}: {relative+len(p):,}/{n-base_n:,}')
    used=np.flatnonzero(count>0)
    edge=1-convolve((count.reshape(old.SHAPE3)>0).astype(np.uint8),np.ones((3,3,3),np.uint8),
                    mode='constant')/27
    views=np.array([int(v).bit_count() for v in mask[used]])
    spacing=old.VOXEL/np.sqrt(np.maximum(count[used].astype(float)*old.STRIDE,1))
    coarse.update(xyz=xyz[used].copy(),rows=rows[used],sources=mask[used],views=views,
        priority=1/np.sqrt(views)+edge.ravel()[used]+np.minimum(2,spacing/.003),
        spacing_m=spacing,fit_m=residual[used],counts=count[used],frontier=edge.ravel()[used],
        occupied=occupied,landmarks=np.concatenate([coarse['landmarks'],*additions]),
        display=np.concatenate(display),total=n)
    patches=refine(coarse,sample,source_rows,stride,manifest['spans'])
    metrics=prioritize(manifest,patches,progress)
    out.mkdir()
    fixed=out/'fixed'
    fixed.mkdir()
    save(fixed/'run.json',manifest)
    np.savez(fixed/'mission.npz',**patches)
    np.save(fixed/'reference.npy',sample[np.argsort(sample[:,0])],allow_pickle=False)
    save(fixed/'native-deficiency.json',dict(metrics=metrics))
    # No full fixed logical digest claim: this short validation seals the
    # ordered source manifest and exact registration sample instead.
    receipt=dict(fixed_sha256=digest(fixed/'run.json'),index_sha256=digest(fixed/'mission.npz'),
        reference_sha256=digest(fixed/'reference.npy'),reference_points=len(sample),stride=stride,
        base_map_sha256=digest(base/'mission.npz'),patches=len(patches['rows']),
        needed_full_export_digest=True,wall_s=time.monotonic()-start)
    save(fixed/'preparation.json',receipt)
    progress(f'Augmented preparation {len(patches["rows"]):,} patches in {receipt["wall_s"]:.2f} s')
    return receipt


def load_prepared(out):
    fixed=out/'fixed'
    manifest=read(fixed/'run.json')
    receipt=read(fixed/'preparation.json')
    for name,key in (('run.json','fixed_sha256'),('mission.npz','index_sha256'),('reference.npy','reference_sha256')):
        require(digest(fixed/name)==receipt[key],'Changed prepared validation input')
    reference=Reference.__new__(Reference)
    reference.compact=True
    reference.n=manifest['points']
    reference.offset=len(header(reference.n))
    reference.sha=receipt['fixed_sha256']  # manifest identity; not a PLY digest in short runs
    reference.index=np.load(fixed/'reference.npy',allow_pickle=False)
    require(reference.index.shape==(receipt['reference_points'],3),'Reference view dimensions')
    reference.index.flags.writeable=False
    reference.folder=fixed.resolve()
    reference.manifest=hashlib.sha256((fixed/'run.json').read_bytes()).digest()
    reference.signature=reference._signature()
    reference.validate(fixed)
    with np.load(fixed/'mission.npz',allow_pickle=False) as f:
        patches=dict(f)
    return manifest,reference,patches


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('source','base','out'):
        p.add_argument(name,type=Path)
    p.add_argument('--detail',type=Path,action='append',required=True)
    a=p.parse_args()
    prepare(a.source,a.base,a.detail,a.out)
