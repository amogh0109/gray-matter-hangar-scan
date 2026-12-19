"""Native full survey using official MuJoCo Warp and lossless split block storage."""
from datetime import datetime,timezone
from pathlib import Path
import hashlib
import ctypes
import os
import shutil
import time
import numpy as np

from .r08_capture import digest,save,require,IDS,SEED,LAYOUT
from .r10_native_store import Writer,Records

FLOOR=8<<30
VOLUMES=tuple(Path(f'{drive}:/GrayMatter-runs') for drive in ('C','D','F'))
# Conservative estimated admission (50% of previous per-head raw allowance,
# above the observed ~26.8% sample). Per-write guards remain authoritative.
HEAD_ALLOWANCE=240_000_000
NAV_ALLOWANCE=50_000_000
PRIMARY_SPARE=500_000_000


def authorized_roots(extra=(),include_defaults=True):
    roots=[p.resolve() for p in VOLUMES if p.is_dir()] if include_defaults else []
    for supplied in extra:
        p=Path(supplied)
        require(p.is_absolute() and p.is_dir() and p.resolve()==p and p!=Path(p.anchor),
                'Additional storage root must be an existing absolute dedicated directory on a new volume')
        roots.append(p)
    require(roots,'At least one explicitly authorized storage root is required')
    require(all(p.resolve().drive.casefold()==p.drive.casefold() for p in roots) and
            len({p.resolve() for p in roots})==len(roots),'Aliased authorized storage roots')
    if os.name=='nt':
        ids=[]
        for p in roots:
            buffer=ctypes.create_unicode_buffer(1024)
            require(bool(ctypes.windll.kernel32.GetVolumeNameForVolumeMountPointW(p.drive+'\\',buffer,len(buffer))),
                    'Could not verify an authorized storage volume')
            ids.append(buffer.value.casefold())
        require(len(set(ids))==len(ids),'Authorized paths refer to the same storage volume')
    return roots


def available_paths(job,storage=None):
    roots=authorized_roots(storage.get('additional_storage_roots',()) if storage else (),
                           not storage.get('external_only',False) if storage else True)
    require(job.parent in roots and not any((p/job.name).exists() for p in roots),
            'Choose unused project directories on supported local volumes')
    return roots


def pack_items(rooms,sizes,primary,head_allowance=HEAD_ALLOWANCE):
    """Conservative best-fit allocation preserving whole-head capacity first."""
    left=dict(rooms)
    for size in sorted(sizes,reverse=True):
        eligible=[p for p,n in left.items() if n>=size]
        if not eligible:return None
        p=min(eligible,key=lambda root:(left[root]//head_allowance-(left[root]-size)//head_allowance,
                                       root==primary,left[root]-size))
        left[p]-=size
    return left


def admission(job,surveys,windows,include_detail=True,storage=None):
    roots=available_paths(job,storage)
    head=storage['head_allowance'] if storage else HEAD_ALLOWANCE
    nav=storage['nav_allowance'] if storage else NAV_ALLOWANCE
    metadata=surveys*len(IDS)*nav+PRIMARY_SPARE
    # Detail writer remains raw at this stage: a conservative full-retained
    # bound for the first selected window batch plus new coarse calibration.
    # Each selected window uses exactly one station; a batch smaller than the
    # station count cannot require more independent coarse captures than windows.
    detail=(windows*1790**2*8+min(windows,len(IDS))*5028*2025*4+100_000_000) if include_detail else 0
    room={p:shutil.disk_usage(p).free-FLOOR for p in roots}
    if storage and include_detail:
        detail=windows*(1790**2*8+1_000_000)+min(windows,len(IDS))*nav+100_000_000
        room[job.parent]-=metadata+min(windows,len(IDS))*nav+100_000_000
        packed=pack_items(room,[1790**2*8+1_000_000]*windows,job.parent,head)
        require(packed is not None,'Insufficient per-volume allocation for initial adaptive tile group')
        room=packed
    else:room[job.parent]-=metadata+detail
    needed=surveys*len(IDS)*head
    print('R10 compressed survey admission (estimates, actual block guard)')
    for p in roots:
        print(p,'free',shutil.disk_usage(p).free,'headroom after planned metadata',room[p])
    print('Estimated retained compressed full survey bytes',needed,'first adaptive raw budget',detail)
    print('Per-head forecast',head,'navigation per head',nav,'reserve per volume',FLOOR,'primary extra',PRIMARY_SPARE)
    require(room[job.parent]>=0 and sum(max(0,n)//head for n in room.values())>=surveys*len(IDS),
            'Insufficient conservative compressed-record allocation with per-volume reserves')
    return room


class Allocator:
    def __init__(self,job,roots,storage=None):
        self.job=job
        self.roots=roots
        self.created={job.parent}
        self.head_allowance=storage['head_allowance'] if storage else HEAD_ALLOWANCE
        self.nav_allowance=storage['nav_allowance'] if storage else NAV_ALLOWANCE

    def room(self):
        return {p:shutil.disk_usage(p).free-FLOOR-(PRIMARY_SPARE if p==self.job.parent else 0) for p in self.roots}

    def root(self,p):
        root=p/self.job.name
        if p not in self.created:
            root.mkdir();self.created.add(p)
        return root

    def guard(self,path,additional=0):
        free=shutil.disk_usage(path).free
        spare=PRIMARY_SPARE if Path(path).drive==self.job.drive else 0
        require(free>=FLOOR+spare+additional,'Native block write would breach volume reserve')

    def head(self,seq,sid):
        rooms=self.room()
        admissible=[p for p,n in rooms.items() if n>=self.head_allowance]
        require(admissible,'No volume can admit the next native head')
        p=min(admissible,key=lambda p:(p==self.job.parent,rooms[p]))
        root=self.root(p)
        dest=root/f'pass{seq}'/'native'
        dest.mkdir(parents=True,exist_ok=True)
        return dest/f'S{sid:02}.ranges.zlib'

    def tile(self,stage,bytes_needed):
        rooms=self.room()
        eligible=[p for p,n in rooms.items() if n>=bytes_needed]
        require(eligible,'No authorized volume can admit this native adaptive tile')
        p=min(eligible,key=lambda p:(p==self.job.parent,rooms[p]))
        if p==self.job.parent:return stage
        dest=self.root(p)/stage.name/'native'
        dest.mkdir(parents=True,exist_ok=True)
        return dest


def calibrations(out,scene,layout,cfg,grid,seq,progress,allocator):
    from .r08_p40_strict import Station
    from .r08_fixed import fit_station
    from . import native
    az,el=grid
    pick=slice(8,None,16)
    estimates=[]
    for setup in layout:
        sid=setup[0]
        allocator.guard(out,allocator.nav_allowance)
        nav=Station(scene,setup,cfg,SEED,seq).navigation()
        pose=native.estimate(native.Observation(az[pick],el[pick],nav))
        relative=f'evidence/S{sid:02}.npz'
        with (out/relative).open('xb') as f:
            np.savez_compressed(f,origin=pose.origin,rotation=pose.rotation,azimuth=az[pick],
                elevation=el[pick],ranges=nav,index_stride=16,full_azimuth=az,full_elevation=el)
        fit=fit_station(out/relative)
        require(fit['accepted'],'Measured building-plane fit refused')
        estimates.append((sid,pose,relative,fit))
        progress(f'S{sid:02} measured registration accepted')
    return estimates


def acquire_head(out,scene,setup,seq,cfg,grid,estimate,heads,margin,support,filt,offset,allocator,adapter=None,rotations=None):
    from .r08_p40_strict import Station
    from .r08_strict_capture import retain,WIDTH
    from .r08_fixed import transform
    sid,pose,relative,fit=estimate
    station=Station(scene,setup,cfg,SEED,seq)
    with np.load(out/relative,allow_pickle=False) as z:
        nav=z['ranges']
    az,el=grid
    tables=np.cos(az),np.sin(az),np.cos(el),np.sin(el)
    path=allocator.head(seq,sid)
    writer=Writer(path,allocator.guard)
    point_hash=hashlib.sha256()
    lines=[]
    count=valid=taps=candidates=0
    before=scene.total
    map_before=filt.map.total
    completed=False
    try:
        for k in range(0,len(az),WIDTH):
            allocator.guard(path.parent,40_000_000)
            block=station.sample(k,min(WIDTH,len(az)-k))
            valid+=int(np.count_nonzero(block>0))
            block[block<=0]=np.nan
            measured=block[8::16,8::16]
            expected=nav[k//16:k//16+len(measured)]
            require(np.array_equal(measured.view('u4'),expected.view('u4')),'Navigation replay differs')
            taps+=measured.size
            selected=filt.select(pose,k*len(el),block)
            candidates+=len(selected)
            support.add(sid,pose.origin,pose.rotation,az[k:k+WIDTH],el,block)
            wire,xyz=retain(block,k,selected,tables,pose,heads,margin)
            if adapter and len(wire):
                valid_fixture=adapter.keep_measured(xyz,heads,margin,rotations)
                wire,xyz=wire[valid_fixture],xyz[valid_fixture]
            if len(wire):
                corrected=transform(xyz,fit)
                require(np.isfinite(corrected).all(),'Invalid calibrated native points')
                writer.append(wire)
                point_hash.update(corrected)
                lines.append(corrected[len(wire)//2].tolist())
                count+=len(wire)
        require(taps==nav.size and scene.total-before==filt.map.total-map_before==len(az)*len(el),
                'Incomplete native sweep')
        completed=True
    finally:
        stored=writer.close(completed)
    record=dict(id=sid,xyz=pose.origin.tolist(),rotation=pose.rotation.tolist(),inverted=False,
        points=count,offset=offset,planeRmsM=pose.rms_m,planeInliers=pose.inliers,valid=valid,
        candidates=candidates,retained=f'evidence/S{sid:02}.native',secondary=False,evidence=relative,
        raw_path=str(path.resolve()),fit=fit,nav_verified=taps,measured_sha256=stored['raw_sha256'],
        xyz_sha256=point_hash.hexdigest(),lines=lines[::max(1,(len(lines)+47)//48)],**stored)
    # Verify the actual compressed file decodes to the exact measured wire.
    h=hashlib.sha256()
    with Records(record) as records:
        for i in range(0,count,500000):
            h.update(records.slice(i,min(i+500000,count)))
    require(h.hexdigest()==stored['raw_sha256'],'Compressed native replay differs')
    return record


def sweep(source,out,seq,prepared,scene,filt,progress,allocator,adapter=None):
    from .r08_strict_capture import identity
    from .mobile_clearance import StaticSupport
    cfg,grid,meta,request,layout,model,seats=prepared
    out.mkdir()
    (out/'evidence').mkdir()
    require(seats['verified'] and not seats['collisions'],'Fixture verification')
    save(out/'request.json',dict(request,sequence=seq,start=datetime.now(timezone.utc).isoformat(),
        acquisition_window_s=(seq+1)*meta['sample_time_estimate_s'],
        peak_acquisition_bound_wh_per_head=(seq+1)*meta['peak_energy_bound_wh'],
        storage='r10-native-delta-xor-zlib-v1',writer_sha256=digest(Path(__file__))))
    save(out/'physics-seating.json',seats)
    estimates=calibrations(out,scene,layout,cfg,grid,seq,progress,allocator)
    heads=np.array([r[1].origin for r in estimates])
    rotations=np.array([r[1].rotation for r in estimates])
    margin=.005+3*max(r[1].rms_m for r in estimates)
    support=StaticSupport()
    stations=[]
    count=0
    for setup,estimate in zip(layout,estimates,strict=True):
        record=acquire_head(out,scene,setup,seq,cfg,grid,estimate,heads,margin,support,filt,count,allocator,adapter,rotations)
        count+=record['points']
        stations.append(record)
        save(out/f"S{record['id']:02}.json",record)
        progress(f"Native S{record['id']:02}: {record['points']:,} rows, {record['encoded_bytes']:,} encoded bytes")
    support.save(out)
    acq=dict(meta,fixture_margin_m=margin,passes=1)
    run=dict(engine='mujoco_warp.rays',profile='1/1',compact=True,installed_ids=list(IDS),
        inverted_ids=[],model=cfg['model'],sequence=seq,layout=LAYOUT,acquisition=acq,points=count,
        native_seed=SEED,stations=stations,collisions=[],fiducials=[],duration_s=meta['sample_time_estimate_s'],
        status='Sealed native compressed range evidence',registration='Measured building planes',
        storage='r10-native-delta-xor-zlib-v1',limitations=cfg['restrictions'])
    if adapter:
        run['hardware_profile']=request['hardware_profile']
        run.update(layout_variant=request['layout_variant'],physical_layout_sha256=request['physical_layout_sha256'],
                   installed_layout=request['installed_layout'],storage_admission=request['storage_admission'])
    require((adapter.identity() if adapter else identity())==request['source_hashes'] and digest(source)==request['upload_sha256'],'Changed physical input')
    save(out/'run.json',run)
    hashes={name:digest(out/name) for name in ('run.json','physics-seating.json','evidence/mobile_support.npz')}
    for row in stations:
        hashes[row['retained']]=row['raw_sha256']
        hashes[row['evidence']]=digest(out/row['evidence'])
    save(out/'fixed-stage.json',dict(profile='1/1',sha256=hashes,request_sha256=digest(out/'request.json')))
    return run
