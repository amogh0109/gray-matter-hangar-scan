"""Standalone full P40 strict MJWarp runner. No raster or duplicate XYZ files.

Use an exclusive local job directory with F scratch and the isolated official
MuJoCo Warp environment. No global monkeypatch, subprocess or legacy ray engine.
"""
import argparse
import ctypes
import hashlib
import json
from pathlib import Path
import os
import shutil
import time
from datetime import datetime,timezone
from importlib.metadata import version

import numpy as np
import warp as wp
from . import native,scene_layout,p40_trial
from .mobile_clearance import StaticSupport
from .r08_capture import SEED,IDS,LAYOUT,save,require,digest
from .r08_fixed import fit_station,transform,correct_pose
from .r08_p40_strict import FixedScene,Station,MapFilter
from .r08_compact import retained_path
from research.industrial.p40_gst_checks import keep_measured

RESERVE=8*1024**3
EST_PASS=1_500_000_000
SECOND_PASS=4_850_000_000
SECOND_IDS=tuple(s for s in IDS if s not in (1,5))
MOBILE=750_000_000
WIDTH=128
ENGINE='mujoco_warp.rays'
HERE=Path(__file__).resolve().parent


def paired(job):
    if job.parent!=Path('D:/GrayMatter-runs'):
        raise ValueError('Use direct child of D:/GrayMatter-runs')
    return Path('F:/GrayMatter-runs')/job.name


def memory():
    status=(ctypes.c_uint64*8)()
    status[0]=64
    if not ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(status)):
        raise OSError('Cannot check available physical memory and commit')
    return status[2],status[4]


def guard(path,additional=0):
    primary=Path(path).drive.upper()=='D:'
    if shutil.disk_usage(path).free<RESERVE+additional+(MOBILE if primary else 0):
        raise OSError('Compact fixed job reserve would be breached')
    for _ in range(120):
        ram,commit=memory()
        if ram>750_000_000 and commit>1_000_000_000:
            return
        time.sleep(1)
    raise MemoryError('Insufficient free RAM or commit')


def identity():
    files=['r08_strict_capture','r08_p40_strict','r08_fixed','r08_calibration','r08_capture','r08_compact',
           'native','engine_scene','engine_contacts','engine_registration','scene_layout',
           'mobile_clearance','p40_trial']
    paths=[HERE/(f+'.py') for f in files]
    paths.extend(scene_layout.ROOT/n for n in (LAYOUT+'.json','p40-used.json','p40_mesh.py',
                                                'p40_gst.py','p40_gst_checks.py'))
    paths.append(native.HANGAR)
    return {p.relative_to(HERE.parent).as_posix():digest(p) for p in paths}


def prepare(source):
    os.environ['GRAYMATTER_LAYOUT']=LAYOUT
    cfg,grid,meta=native.sensor_settings()
    placement=scene_layout.stations()
    require(tuple(s['id'] for s in placement)==IDS and all(not s['inverted'] for s in placement),
            'Invalid head inventory')
    require(tuple(map(len,grid))==(80555,32446) and meta['support_check']=='physics-seating.json',
            'Unexpected native mode')
    power=cfg['power']
    require(2*meta['sample_time_estimate_s']<=power['typical_runtime_s'] and
            2*meta['peak_energy_bound_wh']<=power['capacity_wh'],'Battery budget exceeded')
    meta.update(verified_seats=3*len(IDS),raster_storage='none',cuda_buffers=1,
                ray_engine=ENGINE,mujoco_warp=version('mujoco-warp'),warp=version('warp-lang'),
                mujoco=native.mj.__version__,physical_grid=list(map(len,grid)))
    request=dict(layout=LAYOUT,ids=list(IDS),profile='1/1',seed=SEED,grid=meta['physical_grid'],
                 rays=len(IDS)*meta['rays_per_station'],reserve_bytes=RESERVE,check_only=False,
                 source_hashes=identity(),upload_sha256=digest(source),engine=ENGINE,
                 libs={k:meta[k] for k in ('mujoco','mujoco_warp','warp')})
    layout=native.rig(placement,SEED)
    model=native.scene(source,layout,p40_trial.provider(LAYOUT))
    seats=p40_trial.inspect(model,native.contacts(model),LAYOUT,len(IDS))
    return cfg,grid,meta,request,layout,model,seats


def calibrations(out,scene,layout,cfg,grid,seq,progress):
    az,el=grid
    pick=slice(8,None,16)
    estimates=[]
    for setup in layout:
        sid=setup[0]
        guard(out,50_000_000)
        nav=Station(scene,setup,cfg,SEED,seq).navigation()
        pose=native.estimate(native.Observation(az[pick],el[pick],nav))
        path=f'evidence/S{sid:02}.npz'
        with (out/path).open('xb') as stream:
            np.savez(stream,origin=pose.origin,rotation=pose.rotation,azimuth=az[pick],
                     elevation=el[pick],ranges=nav,index_stride=16,full_azimuth=az,full_elevation=el)
        fit=fit_station(out/path)
        estimates.append((sid,pose,path,fit))
        progress(f'S{sid:02} registered from native taps, calibration accepted={fit["accepted"]}')
    return estimates


def retain(block,k,selected,tables,pose,heads,margin):
    rec=np.empty(len(selected),native.EVIDENCE)
    rec['ray_index']=selected+k*block.shape[1]
    rec['range_m']=block.ravel()[selected]
    if not len(rec):
        return rec,np.empty((0,3),'<f4')
    xyz=native.project(tables,rec['ray_index'],rec['range_m'],pose)
    keep=keep_measured(xyz,heads,margin)
    return rec[keep],xyz[keep]


def one(out,scene,setup,seq,cfg,grid,estimate,heads,margin,support,filt,offset):
    sid,pose,path,fit=estimate
    station=Station(scene,setup,cfg,SEED,seq)
    require(sid==setup[0],'Head order mismatch')
    with np.load(out/path) as z:
        nav=z['ranges']
    az,el=grid
    tables=np.cos(az),np.sin(az),np.cos(el),np.sin(el)
    retained=f'evidence/S{sid:02}.bin'
    secondary=sid in SECOND_IDS
    dest=retained_path(out,dict(id=sid,retained=retained,secondary=secondary))
    guard(dest.parent,475_000_000)
    xyz_hash=hashlib.sha256()
    raw_hash=hashlib.sha256()
    lines=[]
    n=valid=taps=candidates=0
    start=scene.total
    start_map=filt.map.total
    with dest.open('xb') as saved:
        for k in range(0,len(az),WIDTH):
            guard(dest.parent,40_000_000)
            block=station.sample(k,min(WIDTH,len(az)-k))
            valid+=int(np.count_nonzero(block>0))
            block[block<=0]=np.nan
            measured=block[8::16,8::16]
            expected=nav[k//16:k//16+len(measured)]
            require(np.array_equal(measured.view('u4'),expected.view('u4')),'Navigation replay mismatch')
            taps+=measured.size
            selected=filt.select(pose,k*len(el),block)
            candidates+=len(selected)
            support.add(sid,pose.origin,pose.rotation,az[k:k+WIDTH],el,block)
            rec,xyz=retain(block,k,selected,tables,pose,heads,margin)
            if len(rec):
                corrected=transform(xyz,fit)
                require(np.isfinite(corrected).all(),'Invalid calibrated XYZ')
                if saved.write(rec)!=rec.nbytes:
                    raise OSError('Short evidence write')
                raw_hash.update(rec)
                xyz_hash.update(corrected)
                lines.append(corrected[len(rec)//2].tolist())
                n+=len(rec)
    require(taps==nav.size and scene.total-start==filt.map.total-start_map==len(az)*len(el),
            'Incomplete native raster')
    require(raw_hash.hexdigest()==digest(dest),'Raw evidence digest failed')
    return dict(id=sid,xyz=pose.origin.tolist(),rotation=pose.rotation.tolist(),inverted=False,
                points=n,offset=offset,planeRmsM=pose.rms_m,planeInliers=pose.inliers,valid=valid,
                candidates=candidates,retained=retained,secondary=secondary,evidence=path,fit=fit,nav_verified=taps,
                measured_sha256=raw_hash.hexdigest(),xyz_sha256=xyz_hash.hexdigest(),
                lines=lines[::max(1,(len(lines)+47)//48)])


def sweep(source,out,seq,prepared,scene,filt,progress):
    started=time.perf_counter()
    cfg,grid,meta,request,layout,model,seats=prepared
    guard(out.parent,EST_PASS)
    guard(paired(out.parent),SECOND_PASS)
    out.mkdir()
    (out/'evidence').mkdir()
    (paired(out.parent)/out.name/'evidence').mkdir(parents=True)
    save(out/'physics-seating.json',seats)
    require(seats['verified'] and len(seats['planned_seating'])==45 and not seats['collisions'],
            'Support verification failed')
    save(out/'request.json',dict(request,sequence=seq,start=datetime.now(timezone.utc).isoformat(),
         free_bytes=shutil.disk_usage(out).free,required_bytes=RESERVE+EST_PASS+MOBILE,
         secondary_free_bytes=shutil.disk_usage(paired(out.parent)).free,
         secondary_required_bytes=RESERVE+SECOND_PASS,secondary_ids=list(SECOND_IDS),
         acquisition_window_s=(seq+1)*meta['sample_time_estimate_s'],
         peak_acquisition_bound_wh_per_head=(seq+1)*meta['peak_energy_bound_wh']))
    estimates=calibrations(out,scene,layout,cfg,grid,seq,progress)
    heads=np.array([e[1].origin for e in estimates])
    margin=.005+3*max(e[1].rms_m for e in estimates)
    support=StaticSupport()
    stations=[]
    count=0
    for setup,estimate in zip(layout,estimates,strict=True):
        row=one(out,scene,setup,seq,cfg,grid,estimate,heads,margin,support,filt,count)
        count+=row['points']
        stations.append(row)
        save(out/f"S{row['id']:02}.json",row)
        progress(f"pass {seq} S{row['id']:02} verified {row['nav_verified']:,} cached pixels, retained {row['points']:,}")
    support.save(out)
    acq=dict(meta,fixture_margin_m=margin,candidate_count=sum(s['candidates'] for s in stations),
             navigation_taps_recomputed=sum(s['nav_verified'] for s in stations))
    acq['fixture_rejected']=acq['candidate_count']-count
    report=dict(engine=ENGINE,profile='1/1',compact=True,installed_ids=list(IDS),inverted_ids=[],
                model=cfg['model'],sequence=seq,layout=LAYOUT,acquisition=acq,points=count,
                native_seed=SEED,stations=stations,collisions=[],fiducials=[],
                duration_s=meta['sample_time_estimate_s'],status='Sealed native range evidence',
                registration='Measured building planes',evidence_format=dict(retained='<u4 pixel, <f4 metres',
                rows=len(grid[1]),columns=len(grid[0]),navigation_index_stride=16,
                full_support='evidence/mobile_support.npz',range_m=cfg['range_m']),
                limitations=cfg['restrictions']+['One center ray per sample. Beam footprint unverified.',
                'Navigation pixels evaluated first and recomputed identically, counted once.'])
    require(identity()==request['source_hashes'] and digest(source)==request['upload_sha256'],
            'Changed job source')
    save(out/'run.json',report)
    hashes={name:digest(out/name) for name in ('run.json','physics-seating.json','evidence/mobile_support.npz')}
    for s in stations:
        hashes[s['retained']]=s['measured_sha256']
        hashes[s['evidence']]=s['fit']['measurement_sha256']
        require(digest(out/s['evidence'])==hashes[s['evidence']],'Navigation evidence changed')
    save(out/'fixed-stage.json',dict(profile='1/1',sha256=hashes,request_sha256=digest(out/'request.json'),
         fixed_processing_wall_s=time.perf_counter()-started))
    progress(f'pass {seq} sealed {count:,} points')
    return report


def combine(job):
    from .r08_fixed import inspect
    passes=[]
    total=0
    audited=[inspect(job/f'pass{i}',i) for i in range(2)]
    for key in ('seed','source_hashes','upload_sha256','engine','libs'):
        require(audited[0][0][key]==audited[1][0][key],'Pass identity '+key)
    for seq,(_,report,hashes) in enumerate(audited):
        root=job/f'pass{seq}'
        require(report['compact'] and report['engine']==ENGINE,'Unexpected pass')
        stations=[]
        for row in report['stations']:
            origin,R=correct_pose(np.array(row['xyz']),np.array(row['rotation']),row['fit'])
            require(hashes[row['evidence']]==row['fit']['measurement_sha256'] and
                    hashes[row['retained']]==row['measured_sha256'],'Inconsistent pass evidence')
            stations.append(dict(row,source_offset=row['offset'],offset=total+row['offset'],
                            xyz=origin.tolist(),rotation=R.tolist()))
        passes.append(dict(sequence=seq,stations=stations,offset=total,points=report['points'],
            fixed_stage_sha256=digest(root/'fixed-stage.json')))
        total+=report['points']
    first=audited[0][1]
    acq=dict(first['acquisition'],passes=2,phase_dither=False)
    for k in ('candidate_count','navigation_taps_recomputed','fixture_rejected'):
        acq[k]=sum(r['acquisition'][k] for _,r,_ in audited)
    acq['fixture_margin_m']=max(r['acquisition']['fixture_margin_m'] for _,r,_ in audited)
    result=dict(first,stations=passes[0]['stations'],passes=passes,points=total,sequence=[0,1],
                duration_s=2*first['duration_s'],acquisition=acq,status='Calibrated measured streams',
                limitations=[s for s in first['limitations'] if 'One scan' not in s]+
                ['Two full sweeps. Shared biases. Installed power and phase unverified.'])
    out=job/'combined'
    out.mkdir()
    save(out/'run.json',result)
    return result


def run(source,job,*,check=False,resume=False):
    source=Path(source).resolve()
    job=Path(job).resolve()
    started=time.perf_counter()
    wp.config.kernel_cache_dir=os.environ['WARP_CACHE_PATH']
    wp.init()
    prepared=prepare(source)
    _,grid,meta,request,layout,model,seats=prepared
    if check:
        print('admission',shutil.disk_usage(job.parent).free,RESERVE+2*EST_PASS+MOBILE,
              shutil.disk_usage(paired(job).parent).free,RESERVE+2*SECOND_PASS, memory())
        print('seats',seats['verified'],len(seats['planned_seating']),'collisions',len(seats['collisions']))
        return
    if not resume and (job.exists() or paired(job).exists()):
        raise FileExistsError('Use an exclusive paired folder')
    job.mkdir(parents=False,exist_ok=resume)
    paired(job).mkdir(parents=False,exist_ok=resume)
    def log(msg):
        line=f'{time.perf_counter()-started:.2f}s {msg}'
        print(line,flush=True)
        with (job/'progress.log').open('a',encoding='utf8') as f:
            f.write(line+'\n')
    if not seats['verified'] or seats['collisions']:
        save(job/'physics-seating.json',seats)
        raise ValueError('Contact or invalid fixture seats')
    done=[]
    for seq in (0,1):
        folder=job/f'pass{seq}'
        if folder.exists():
            require(resume and (folder/'fixed-stage.json').exists(),'Only resume sealed passes')
            seal=json.loads((folder/'fixed-stage.json').read_bytes())
            saved=json.loads((folder/'request.json').read_bytes())
            require(digest(folder/'request.json')==seal['request_sha256'] and
                    all(saved[k]==v for k,v in request.items()),'Changed pass identity')
            for name,h in seal['sha256'].items():
                store=paired(job)/folder.name if name in (f'evidence/S{s:02}.bin' for s in SECOND_IDS) else folder
                path=(store/name).resolve()
                require(path.is_relative_to(store) and digest(path)==h,'Changed compact evidence')
            done.append(seq)
    guard(job,(2-len(done))*EST_PASS)
    guard(paired(job),(2-len(done))*SECOND_PASS)
    scene=FixedScene(model)
    filt=MapFilter(native.model_from_meshes({'hangar':native.stl_bytes(native.HANGAR)}),*grid)
    for seq in (0,1):
        if seq not in done:
            sweep(source,job/f'pass{seq}',seq,prepared,scene,filt,log)
    result=combine(job)
    log(f"combined {result['points']:,} measured rows")
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path)
    parser.add_argument('job',type=Path)
    parser.add_argument('--check',action='store_true')
    parser.add_argument('--resume',action='store_true')
    args=parser.parse_args()
    run(args.source,args.job,check=args.check,resume=args.resume)
