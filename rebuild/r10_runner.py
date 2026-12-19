"""Autonomous fresh/staged R10 fixed-detail and sequential rover workflow."""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import time
import numpy as np
from .r08_capture import digest,save,require
from .r08_strict_mission import require_cuda
from .r10_evidence import baseline,detail_stage,take_xyz,read

FLOOR=8<<30
PRIMARY=Path('C:/GrayMatter-runs')
SECONDARY=Path('F:/GrayMatter-runs')
# These are the existing native writer's admission allowances. Keep the
# desktop-side admission independent of CUDA-specific package imports.
EST_PASS=1_500_000_000
SECOND_PASS=4_850_000_000
MOBILE=750_000_000


def fresh_admission(job,windows,surveys=2,power=None,storage=None):
    """Use available project volumes without weakening per-volume safeguards."""
    require(windows>0 and surveys in (1,2),'Expected one or two native surveys and a positive detail batch')
    from .r10_power import begin,stock,window_allowance
    from .r10_detail import COARSE_SECONDS,DETAIL_SECONDS
    from .r10_native_capture import admission
    ledger=begin(surveys,power or stock())
    return admission(job,surveys,windows,window_allowance(ledger,1,COARSE_SECONDS,DETAIL_SECONDS)>0,storage)


def staged_manifest(base,details,source):
    manifest=baseline(base,2)
    require(digest(source)==manifest['upload_sha256'],'Upload differs from staged evidence')
    for detail in details:
        manifest=detail_stage(manifest,detail)
    require(manifest['details'],'At least one sealed targeted detail campaign required')
    # These receipts represent independently charged engineering campaigns,
    # not a verified autonomous charge sequence on the same batteries.
    manifest['physical_schedule']='Staged comparisons only; cross-campaign battery logistics unverified'
    manifest['duration_s']+=sum(r['modeled_duration_s'] for r in manifest['details'])
    return manifest


def preview_manifest(manifest):
    indices=[0,manifest['points']-1]
    for s in manifest['spans']:
        if s['kind']=='window' and s['points']:
            indices.extend([s['offset'],s['offset']+s['points']-1])
    points=take_xyz(manifest,indices)
    require(np.isfinite(points).all(),'Invalid measured native samples')
    print('Manifest',manifest['points'],'native calibrated rows',len(manifest['spans']),
          'spans',len(indices),'exact source row probes')
    return points


def preview_planner(manifest,base):
    """Bounded native row sample to test augmented planner API, not a full build."""
    from .r09_plan import refine,PatchMission
    from .r08_plan import LAUNCH
    from .r10_detail import neighborhoods
    from .r09_density_probe import support
    index_path=base/'mission.npz'
    request=read(base/'drive-request.json')
    require(digest(index_path)==request['job_files']['mission.npz'],'Changed measured navigation index')
    with np.load(index_path,allow_pickle=False) as f:
        coarse=dict(f)
    parts=[]
    for span in manifest['spans']:
        n=min(256,span['points'])
        if n:
            parts.append(np.linspace(span['offset'],span['offset']+span['points']-1,n,dtype=np.int64))
    rows=np.unique(np.concatenate(parts))
    points=take_xyz(manifest,rows)
    # Only a bounded interface probe. Do not treat reduced sample as the
    # final density map or clear new free space with unmeasured rays.
    coarse['total']=manifest['points']
    fine=refine(coarse,points,rows,max(1,manifest['points']//len(rows)),manifest['spans'])
    mission=PatchMission(fine)
    choice=mission.choose(np.r_[LAUNCH,0.])
    require(choice is not None,'No supported measured probe goal')
    np.testing.assert_array_equal(take_xyz(manifest,[choice['row']])[0],choice['aim'])
    center=np.array([choice['aim']])
    native=neighborhoods(manifest,center)[0]
    models={s['id']:s for s in manifest['stations']}
    metric=support(center[0],*native,station_models=models)
    print('Bounded augmented planner',len(rows),'native rows',len(fine['rows']),'patches',
          'exact planned row',choice['row'],'approach',choice['travel_m'],'m')
    print('Native density probe',metric)
    return choice


def fresh_fixed(source,job,windows,progress,surveys=2,power=None,adapter=None):
    from .r08_strict_capture import prepare,FixedScene,MapFilter
    from .r10_native_capture import sweep,Allocator,available_paths,PRIMARY_SPARE
    from . import native
    from .r10_index import build
    from .r10_detail import plan,capture,COARSE_SECONDS,DETAIL_SECONDS
    from .r10_power import begin,stock,window_allowance,powered_idle
    power=power or stock()
    require(not power['configured'] or adapter and power.get('mode')=='r11-powered',
            'External pack requires the separately qualified powered scene')
    require(window_allowance(begin(surveys,power),1,COARSE_SECONDS,DETAIL_SECONDS)>0,
            'Fresh adaptive acquisition requires a qualified power schedule or one stock-battery survey')
    fresh_admission(job,windows,surveys,power,adapter.storage if adapter else None)
    require_cuda()
    roots=available_paths(job,adapter.storage if adapter else None)
    job.mkdir()
    if adapter:
        save(job/'run-request.json',dict(source=str(source),upload_sha256=digest(source),layout_variant=adapter.variant,
             physical_layout_sha256=adapter.layout_sha256,surveys=surveys,allocation_windows=windows,
             logical_windows=adapter.logical_windows,anchors=adapter.anchor_count,energy=power,storage=adapter.storage,
             source_hashes=adapter.identity(),physical_dispatch=False,started_epoch_s=time.time()))
    secondary=job
    allocator=Allocator(job,roots,adapter.storage if adapter else None)
    prepared=adapter.prepare(source) if adapter else prepare(source)
    cfg,(az,el),meta,request,layout,model,seats=prepared
    require(seats['verified'] and not seats['collisions'],'Initial fixture audit failed')
    scene=FixedScene(model)
    filt=MapFilter(native.model_from_meshes({'hangar':native.stl_bytes(native.HANGAR)}),az,el)
    for seq in range(surveys):
        sweep(source,job/f'pass{seq}',seq,prepared,scene,filt,progress,allocator,adapter)
    del scene,filt,prepared,model
    manifest=baseline(job,surveys)
    manifest['power_ledger']=begin(surveys,power)
    manifest['physical_schedule']='Native surveys and energy-bounded adaptive windows; no recharge credit'
    if adapter:
        manifest['duration_s']=manifest['power_ledger']['elapsed_s']
        manifest['physical_schedule']='R11 external-only engineering schedule, all 15 heads powered through the fixed phase; no recharge or physical dispatch'
    iteration=0
    while True:
        available=max(window_allowance(manifest['power_ledger'],sid,COARSE_SECONDS,DETAIL_SECONDS) for sid in manifest['installed_ids'])
        if available<1:
            reason='Modeled scanner battery allowance exhausted' if adapter else 'Peak-bound scanner battery allowance exhausted'
            break
        if shutil.disk_usage(secondary).free<FLOOR+PRIMARY_SPARE+250_000_000:
            reason='Adaptive fixed evidence storage reserve'
            break
        survey=secondary/f'survey-{iteration:03d}'
        survey.mkdir()
        manifest['manifest_path']=str(survey/'run.json')
        save(survey/'run.json',manifest)
        tick=time.monotonic()
        if adapter:
            from .r11_adaptive import plan as powered_plan,allocation
            from .r10_incremental import sample_reference
            sample,rows,stride=sample_reference(manifest,progress)
            save(survey/'planning-index.json',dict(manifest_sha256=digest(survey/'run.json'),
                stride=stride,rows=len(rows),sample_sha256=hashlib.sha256(sample).hexdigest(),
                measured_only=True))
            selection=powered_plan(manifest,sample,rows,adapter.logical_windows,adapter.anchor_count,progress)
        else:
            reference,patches,sample,rows=build(manifest,survey,progress)
            selection=plan(manifest,sample,rows,windows,progress=progress)
            del reference,patches
        del sample,rows
        if adapter:
            elapsed=time.monotonic()-tick
            manifest['power_ledger']=powered_idle(manifest['power_ledger'],elapsed)
            manifest['duration_s']=manifest['power_ledger']['elapsed_s']
            selection['planning_idle_wall_s']=elapsed
            selection=allocation(selection,manifest['power_ledger'],windows,survey,allocator=allocator)
            # Retain the measured planning snapshot and its index seal. This
            # second metadata-only baseline binds the observed powered wait.
            manifest['manifest_path']=str(survey/'capture-baseline.json')
            save(survey/'capture-baseline.json',manifest)
        save(survey/'detail-plan.json',selection)
        if not selection['windows']:
            reason=('Modeled powered planning wait or storage exhausted adaptive allowance' if selection.get('power_storage_pruned_windows')
                    else 'No supported new measured deficiency windows')
            break
        estimate=(sum(w.get('window_cells',1790**2)*8 for w in selection['windows'][:windows])+
                  len(selection['per_head_windows'])*5028*2025*4+100_000_000)
        if not adapter and shutil.disk_usage(secondary).free<FLOOR+estimate+PRIMARY_SPARE:
            reason='Adaptive native window capacity hold'
            break
        detail=secondary/f'detail-{iteration:03d}'
        base_path=Path(manifest['manifest_path'])
        result=capture(source,base_path,survey/'detail-plan.json',detail,progress,adapter,allocator if adapter else None)
        if adapter and not result['points']:
            manifest['power_ledger']=result['power_ledger'];manifest['duration_s']=result['power_ledger']['elapsed_s']
            manifest.setdefault('detail_attempts',[]).append(dict(root=str(detail),sha256=digest(detail/'result.json'),status=result['status']))
            reason='Powered logical stage stopped before first window at storage reserve';break
        manifest=detail_stage(manifest,detail)
        manifest['duration_s']+=result['modeled_added_duration_s']
        manifest['power_ledger']=result['power_ledger']
        if adapter:
            manifest['duration_s']=manifest['power_ledger']['elapsed_s']
            if result['status']!='complete':
                reason='Powered logical stage sealed its storage-limited measured prefix';break
        iteration+=1
    manifest['adaptive_stop']=reason
    progress(f'Fixed detail phase complete: {reason}')
    return manifest,secondary


def rover(source,manifest,out,progress,adapter=None):
    from .r10_index import build
    from .r09_runner import SequenceInstrument
    from .r09_robot_pass import StripController
    from .r09_sensor import MR130
    from .r09_plan import PatchMission
    if adapter:
        from .r11_active_localization import ActiveStripController
    else:
        ActiveStripController=StripController
    from .r08_drive import physics,Hold,STOW_SCREEN
    fixed=out/'fixed'
    fixed.mkdir()
    save(fixed/'run.json',manifest)
    from .r10_native_capture import PRIMARY_SPARE
    reference,patches,sample,rows=build(manifest,fixed,progress,probe=True,reserve_extra=PRIMARY_SPARE if adapter else 0)
    del sample,rows
    motion=out/'motion'
    motion.mkdir()
    source_paths=('r10_runner','r10_index','r10_evidence','r10_detail','r09_plan','r09_robot_pass',
                  'r09_sensor','r09_registration','r09_store','r08_drive','r08_motion','r08_guard')
    if adapter:
        source_paths+=('r11_active_localization','r11_pose_rank')
    request=dict(fixed=str(fixed.resolve()),fixed_sha256=digest(fixed/'run.json'),
        index_sha256=digest(fixed/'mission.npz'),fixed_index_sha256=digest(fixed/'fixed-index.json'),
        source_hashes={name:digest(Path(__file__).with_name(name+'.py')) for name in source_paths},
        backend='mujoco_warp.rays',ray_device='cuda:0',physical_dispatch=False)
    if adapter:
        request.update(hardware_profile=manifest['hardware_profile'],physical_scene_hashes=manifest['build_hashes'])
    save(motion/'request.json',request)
    if adapter:
        require(adapter.identity()==manifest['build_hashes'],'Powered scene changed before mobile motion')
    m,d,seats=adapter.mobile(source) if adapter else physics(source)
    save(motion/'mobile-physics-seating.json',seats)
    io=SequenceInstrument(m,d,None)
    driver=io.motion
    require(not driver.events and driver.envelope['height_m']<=STOW_SCREEN and
            driver.envelope['radius_m']+.39<=1.1,'Unverified mobile launch envelope')
    io.device=MR130(m,d,motion,fixed_dir=fixed,reference=reference,backend='mujoco_warp')
    limit=43200-manifest['duration_s']
    require(limit>12,'Nominal powered time exhausted')
    log=dict(release='R11' if adapter else 'R10',physical_dispatch=False,backend='mujoco_warp',ray_device='cuda:0',
             warmup_s=600,limit_s=limit,view_limit=None,envelope=driver.envelope)
    def ready():
        return (shutil.disk_usage(motion).free>FLOOR+(PRIMARY_SPARE if adapter else 0)+41_000_000+75_000_000+
                io.telemetry_bytes+len(driver.trace)*3000 and io.telemetry_bytes<384*1024**2)
    try:
        control=ActiveStripController(patches,io,log,progress,limit,None,mission_factory=PatchMission)
        log['status']=control.run(ready)
    except Hold as exc:
        log['status']='HOLD: '+str(exc)
    finally:
        log.update(trace=driver.trace,events=driver.events,stats=driver.stats,
            s300_counts=io.counts,s300_native_rays=io.navigation_rays,s300_ray_engine='mujoco_warp.rays',
            s300_ray_device='cuda:0',duration_s=float(d.time))
        save(motion/'motion.json',log)
        if io.samples:
            np.savez_compressed(motion/'s300.npz',points=np.concatenate(io.samples),lengths=list(map(len,io.samples)))
        fusion=io.device.close(merge=False)
        result=dict(status=log.get('status','exception'),fixed=fusion['fixed_points'],mobile=fusion['mobile_points'],
            merged=fusion['merged_points'],accepted=fusion['accepted_frames'],exposures=len(fusion['frames']),
            duration_s=log['duration_s'],fixed_duration_s=manifest['duration_s'],motion_events=len(log['events']),
            physical_dispatch=False,physical_schedule=manifest['physical_schedule'])
        if adapter:
            from .r11_mobile_energy import audit
            energy=audit(manifest['duration_s'],log['duration_s'],len(fusion['frames']))
            save(motion/'mobile-energy.json',energy)
            result['mobile_energy']=energy
        save(motion/'mission-result.json',result)
        progress(f"R10 {result['status']}: {result['accepted']}/{result['exposures']} accepted")
    return result


def launch(source,job,windows=32,base=None,details=(),surveys=2,power=None,adapter=None):
    """Private manual launch; common backend for both interfaces."""
    source=Path(source).resolve(strict=True)
    job=Path(job).resolve()
    start=time.monotonic()
    require(not adapter or base is None,'Powered scene requires all new measured fixed evidence')
    def progress(message):
        line=f'{time.monotonic()-start:.2f}s {message}'
        print(line,flush=True)
        if adapter and job.is_dir():
            with (job/'progress.log').open('a',encoding='utf8') as file:file.write(line+'\n')
    if base is None:
        manifest,out=fresh_fixed(source,job,windows,progress,surveys,power,adapter)
    else:
        require(not job.exists() and job.parent.is_dir() and shutil.disk_usage(job.parent).free>=FLOOR+250_000_000,
                'Insufficient staged mission capacity')
        manifest=staged_manifest(base,details,source)
        require_cuda()
        job.mkdir()
        out=job
    result=rover(source,manifest,out,progress,adapter)
    from .r10_export import seal
    summary=seal(out)
    if adapter:progress(f"R11 closed cloud: {summary['points']:,} rows, PLY SHA-256 {summary['merged_sha256']}")
    return out,result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('job',type=Path)
    p.add_argument('--detail-windows',type=int,default=32)
    p.add_argument('--surveys',type=int,choices=(1,2),default=2)
    p.add_argument('--power-profile',type=Path)
    p.add_argument('--base',type=Path)
    p.add_argument('--detail',type=Path,action='append',default=[])
    p.add_argument('--check',action='store_true')
    p.add_argument('--probe',action='store_true',help='Bounded measured planner interface with --check --base')
    a=p.parse_args()
    from .r10_power import profile
    power=profile(a.power_profile)
    if a.check:
        if a.base:
            manifest=staged_manifest(a.base,a.detail,a.source)
            preview_manifest(manifest)
            if a.probe:
                preview_planner(manifest,a.base)
        else:
            fresh_admission(a.job.resolve(),a.detail_windows,a.surveys,power)
    else:
        require(os.getenv('GRAYMATTER_R10_MANUAL')=='1','Complete R10 run requires manual launch')
        print(launch(a.source,a.job,a.detail_windows,a.base,a.detail,a.surveys,power))
