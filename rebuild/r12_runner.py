"""Manual R12 engineering runner with safe bounded recovery and staged validation."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import time

import numpy as np

from .r08_capture import digest,require,save
from .r08_registration import Reference
from .r08_drive import Hold,STOW_SCREEN
from .r09_runner import SequenceInstrument
from .r11_runner import PoweredScene
from .r10_native_capture import FLOOR,PRIMARY_SPARE
from .r12_live import Controller,MR130


SOURCE=Path(__file__).resolve().parents[1]
FILES=('r12_runner','r12_live','r12_registration','r12_sensor','r12_mobile_recovery','r12_navigation_state',
       'r09_registration','r09_sensor','r09_robot_pass','r11_active_localization','r08_drive',
       'r08_motion','r08_guard','r08_wrist_mjwarp','r10_runner','r11_runner')


def read(path):
    return json.loads(Path(path).read_bytes())


def staged_inputs(old,index,source):
    """Verify the already-measured fixed map, no prior mobile data enters planning."""
    old,index,source=map(Path,(old,index,source))
    fixed=old/'fixed'
    request=read(old/'motion/request.json')
    manifest=read(fixed/'run.json')
    block_index=read(fixed/'fixed-index.json')
    meta=read(index.parent/'index.json')
    require(digest(source)==manifest['upload_sha256'] and
            digest(fixed/'run.json')==request['fixed_sha256']==block_index['manifest_sha256'] and
            digest(fixed/'mission.npz')==request['index_sha256'] and
            digest(fixed/'fixed-index.json')==request['fixed_index_sha256'] and
            manifest['points']==block_index['points']==meta['points'] and
            block_index['sha256']==meta['fixed_sha'],'Changed measured fixed evidence')
    p=np.load(index,mmap_mode='r',allow_pickle=False)
    stride=(manifest['points']+11999999)//12000000
    require(p.shape==(meta['sample'],3) and meta['sample']==(manifest['points']+stride-1)//stride and
            p.dtype==np.dtype('<f4') and hashlib.sha256(p).hexdigest()==meta['index_sha'],
            'Changed deterministic measured registration view')
    # Fixed physical layout qualification is identical; do not use a new
    # scene with old rays, or source its viewpoints from the prior motion.
    adapter=PoweredScene.load(manifest['layout_variant'])
    require(adapter.layout_sha256==manifest['physical_layout_sha256'],'Changed fixed physical layout')
    # Verify the original hash-bound physical source set without importing the
    # GPU runtime during a host-only check. The real launch also checks CUDA.
    for relative,expected in manifest['build_hashes'].items():
        path=(SOURCE/relative).resolve()
        require(path.is_relative_to(SOURCE) and path.is_file() and digest(path)==expected,
                'Changed fixed physical acquisition configuration: '+relative)
    return manifest,block_index,meta,p,adapter


def prepare_staged(old,job,source,index,*,continuation=False):
    from .merged_stream import header
    manifest,block,meta,p,adapter=staged_inputs(old,index,source)
    require(adapter.identity()==manifest['build_hashes'],'Changed powered scene source set before motion')
    job.mkdir()
    fixed=job/'fixed';fixed.mkdir()
    for name in ('run.json','mission.npz','fixed-index.json'):
        original=old/'fixed'/name
        shutil.copyfile(original,fixed/name)
        require(digest(original)==digest(fixed/name),'Changed copied measured map')
    ref=Reference.__new__(Reference)
    ref.compact=True;ref.n=manifest['points'];ref.offset=len(header(ref.n));ref.sha=block['sha256']
    ref.index=p;ref.index.flags.writeable=False;ref.folder=fixed.resolve()
    ref.manifest=hashlib.sha256((fixed/'run.json').read_bytes()).digest();ref.signature=ref._signature()
    ref.validate(fixed)
    with np.load(fixed/'mission.npz',allow_pickle=False) as z:
        patches=dict(z)
    require(int(patches['total'])==ref.n,'Measured map has changed count')
    save(job/'r12-request.json',dict(release='R12',scope=('Operator continuation with fresh calibrated rover launch' if continuation else
                                                         'Bounded same-layout staged measured-only validation'),
         original_fixed=str((old/'fixed').resolve()),index_sha256=meta['index_sha'],
         fixed_manifest_sha256=digest(fixed/'run.json'),source_sha256=digest(source),
         source_hashes=source_hashes(),physical_dispatch=False))
    return manifest,ref,patches,adapter


def source_hashes():
    return {name:digest(Path(__file__).with_name(name+'.py')) for name in FILES}


def seed_previous(controller,old,index,progress):
    """Use only previously accepted native wrist returns as measured support."""
    from .r09_plan import PatchMission
    from .r09_store import frame_bytes
    old=Path(old);fusion=read(old/'motion/fusion.json');summary=read(old/'summary.json')
    stop=read(old/'operator-stop.json');assessment=read(old/'assessment.json')
    require(stop['worker_stopped'] and digest(old/'motion/fusion.json')==summary['fusion_sha256'] and
            digest(old/'motion/motion.json')==summary['motion_sha256'] and
            assessment['merged_sha256']==summary['merged_sha256'],'Changed previous accepted wrist evidence')
    base=read(index.parent/'measured-base.json')
    require(base['source_sha256']==summary['motion_sha256'],'Changed estimated base lineage')
    estimates=base['estimates'];times=np.array([r['t'] for r in estimates]);observations={}
    in_observations=False;buf=[]
    with (old/'motion/motion.json').open(encoding='utf8') as file:
        for line in file:
            if line.startswith('  "'):
                if in_observations:break
                in_observations=line.startswith('  "observations":')
            if not in_observations:continue
            if line.startswith('    {') and not line.startswith('     '):buf=[line]
            elif buf:
                buf.append(line)
                if line.startswith('    }') and not line.startswith('     '):
                    r=json.loads(''.join(buf).rstrip().rstrip(','));observations[round(r['t'],6)]=r;buf=[]
    mission=controller.mission;row_index={int(row):i for i,row in enumerate(mission.rows)}
    points=0;count=0;closed=0
    for i,frame in enumerate(fusion['frames']):
        if not frame['accepted']:continue
        witness=observations[round(frame['t'],6)];row=int(witness['row'])
        j=int(np.argmin(abs(times-frame['t'])))
        require(witness['accepted'] and witness['points']==frame['points'] and abs(times[j]-frame['t'])<1e-5 and row in row_index,
                'Previous accepted wrist observation lineage changed')
        xyz=np.frombuffer(frame_bytes(old/'motion',i,frame),'<f4').reshape(-1,3)
        choice=dict(row=row,yaw=estimates[j]['pose'][2],aim=mission.index['xyz'][row_index[row]].tolist())
        # Use the established measured witness/novelty feedback directly;
        # historical measurements must not count as fresh recovery successes.
        closed+=PatchMission.feedback(mission,choice,frame,xyz)
        points+=len(xyz);count+=1
        if count%5==0:progress(f'Prior accepted measured support: {count}/{fusion["accepted_frames"]} views, {points:,} rows')
    require(count==fusion['accepted_frames'] and points==fusion['mobile_points'],'Incomplete previous accepted support')
    mission.retries.clear();mission.last=None;mission.direction=None;mission.log.clear()
    result=dict(source=str(old.resolve()),source_fusion_sha256=summary['fusion_sha256'],accepted_frames=count,
                measured_points=points,confirmed_fixed_witness_patches=closed,measured_wrist_voxels=len(mission.wrist_cells),
                current_raw_pose_unchanged_by_seed=True,old_anchors_reused=False,
                scope='Prior accepted measured surface/obstacle support; no previous controller state or score input')
    mission.log.append(dict(reason='Loaded verified historical measured surface support',result='prior support',**result))
    return result


def rover(source,job,manifest,reference,patches,adapter,*,views=None,seconds=None,wall=None,prior=None,prior_index=None):
    fixed=job/'fixed';motion=job/'motion';motion.mkdir()
    save(motion/'request.json',dict(release='R12',fixed=str(fixed.resolve()),
         fixed_sha256=digest(fixed/'run.json'),index_sha256=digest(fixed/'mission.npz'),
         fixed_index_sha256=digest(fixed/'fixed-index.json'),source_hashes=source_hashes(),
         backend='mujoco_warp.rays',ray_device='cuda:0',physical_dispatch=False,
         hardware_profile=manifest['hardware_profile'],physical_scene_hashes=manifest['build_hashes']))
    started=time.monotonic()
    def progress(message):
        line=f'{time.monotonic()-started:.2f}s {message}'
        print(line,flush=True)
        with (job/'progress.log').open('a',encoding='utf8') as f:f.write(line+'\n')
    model,data,seats=adapter.mobile(source)
    save(motion/'mobile-physics-seating.json',seats)
    io=SequenceInstrument(model,data,None);driver=io.motion
    require(not driver.events and driver.envelope['height_m']<=STOW_SCREEN and
            driver.envelope['radius_m']+.39<=1.1,'Unverified mobile launch envelope')
    io.device=MR130(model,data,motion,fixed_dir=fixed,reference=reference,backend='mujoco_warp')
    prior_result=read(prior/'motion/mission-result.json') if prior else None
    prior_seconds=prior_result['duration_s'] if prior_result else 0.
    limit=min(43200-manifest['duration_s']-prior_seconds, float('inf') if seconds is None else seconds)
    require(limit>12,'Modeled mobile time exhausted')
    log=dict(release='R12',physical_dispatch=False,backend='mujoco_warp',ray_device='cuda:0',
             warmup_s=600,limit_s=limit,view_limit=views,envelope=driver.envelope,prior_rover_s=prior_seconds,
             continuation=bool(prior),fresh_calibrated_launch=True)
    def ready():
        return (not (job/'stop.request').exists() and
                (wall is None or time.monotonic()-started<wall) and
                shutil.disk_usage(motion).free>FLOOR+PRIMARY_SPARE+116_000_000+
                io.telemetry_bytes+len(driver.trace)*3000 and io.telemetry_bytes<384*1024**2)
    try:
        controller=Controller(patches,io,log,progress,limit,views)
        if prior:
            support=seed_previous(controller,prior,prior_index,progress)
            save(job/'prior-wrist-support.json',support)
            log['prior_wrist_support']=support
            progress(f"Prior wrist support loaded: {support['accepted_frames']} accepted views, {support['confirmed_fixed_witness_patches']} supported patches")
        log['status']=controller.run(ready)
        if (job/'stop.request').exists():
            log['operator_stop_requested']=True
            log['status']='Operator stop at motion boundary: '+log['status']
    except Hold as exc:
        log['status']='HOLD: '+str(exc)
    finally:
        log.update(trace=driver.trace,events=driver.events,stats=driver.stats,s300_counts=io.counts,
                   s300_native_rays=io.navigation_rays,s300_ray_engine='mujoco_warp.rays',
                   s300_ray_device='cuda:0',duration_s=float(data.time),wall_s=time.monotonic()-started)
        save(motion/'motion.json',log)
        if io.samples:
            np.savez_compressed(motion/'s300.npz',points=np.concatenate(io.samples),lengths=list(map(len,io.samples)))
        fusion=io.device.close()
        from .r11_mobile_energy import audit
        energy=audit(manifest['duration_s'],float(data.time),len(fusion['frames']))
        if prior_result:
            energy['continuation_cumulative_model']=audit(manifest['duration_s'],prior_seconds+float(data.time),
                                                         prior_result['exposures']+len(fusion['frames']))
        save(motion/'mobile-energy.json',energy)
        result=dict(release='R12',status=log.get('status','exception'),fixed=fusion['fixed_points'],mobile=fusion['mobile_points'],
                    merged=fusion['merged_points'],accepted=fusion['accepted_frames'],exposures=len(fusion['frames']),
                    duration_s=log['duration_s'],wall_s=log['wall_s'],motion_events=len(log['events']),
                    fixed_duration_s=manifest['duration_s'],physical_dispatch=False,mobile_energy=energy,
                    scope=('Staged fixed map and validated prior measured wrist support, fresh calibrated rover launch; '
                           'not an uninterrupted physics resume') if prior else
                          'Staged fixed map, fresh bounded motion' if views else 'Fresh autonomous engineering simulation')
        save(motion/'mission-result.json',result)
        if prior_result:
            old_fusion=read(prior/'motion/fusion.json')
            save(job/'continuation-manifest.json',dict(release='R12',scope='Separated fixed, prior accepted wrist and new accepted wrist evidence; fresh calibrated start',
                 fixed_manifest_sha256=digest(fixed/'run.json'),fixed_points=fusion['fixed_points'],
                 prior_job=str(prior.resolve()),prior_fusion_sha256=digest(prior/'motion/fusion.json'),
                 prior_mobile_sha256=old_fusion['sha256']['mobile.ply'],prior_mobile_points=old_fusion['mobile_points'],
                 new_fusion_sha256=digest(motion/'fusion.json'),new_mobile_sha256=fusion['sha256']['mobile.ply'],
                 new_mobile_points=fusion['mobile_points'],union_points=fusion['fixed_points']+old_fusion['mobile_points']+fusion['mobile_points'],
                 physical_dispatch=False,independent_union_assessment='pending'))
        progress(result)
    return result


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',type=Path,default=SOURCE/'public/models/b787_10.stl')
    parser.add_argument('--output-volume',type=Path,required=True)
    parser.add_argument('--job',type=Path,required=True)
    parser.add_argument('--staged',type=Path,help='Verified same-layout fixed measurements for a bounded diagnostic')
    parser.add_argument('--reference-index',type=Path)
    parser.add_argument('--views',type=int,default=6)
    parser.add_argument('--seconds',type=float,default=300.)
    parser.add_argument('--wall',type=float,default=240.)
    parser.add_argument('--continue-robot',action='store_true',help='Fresh rover from calibrated launch on the same sealed measured fixed map, with previous accepted surface support')
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--run',action='store_true',help='Explicit operator-authorized acquisition; otherwise check only')
    mode.add_argument('--check',action='store_true',help='Host-only preflight (also the default)')
    args=parser.parse_args(argv)
    root=args.output_volume.resolve(strict=True);job=args.job.resolve();source=args.source.resolve(strict=True)
    require(job.parent==root and not job.exists(),'Choose an unused job directly under the authorized output root')
    from .r11_storage import configuration,runtime_environment
    configuration(output=root,external_only=True)
    require(shutil.disk_usage(root).free>FLOOR+PRIMARY_SPARE+250_000_000,'Preserve external storage reserve')
    if args.staged:
        require(args.reference_index is not None and 1<=args.views<=12 and 12<args.seconds<=600 and 0<args.wall<=600,
                'Bounded staged validation requires measured fixed index and finite limits')
        manifest,_,meta,_,_=staged_inputs(args.staged,args.reference_index,source)
        if args.continue_robot:
            previous=read(args.staged/'motion/mission-result.json')
            require(read(args.staged/'operator-stop.json')['worker_stopped'] and
                    43200-manifest['duration_s']-previous['duration_s']>12,'No modeled continuation time remains')
            print(f'R12 continuation check passed: {manifest["points"]:,} same-layout fixed rows, {meta["sample"]:,} registration rows; {43200-manifest["duration_s"]-previous["duration_s"]:.2f}s cumulative nominal remaining',flush=True)
        else:print(f'R12 staged check passed: {manifest["points"]:,} fixed rows, {meta["sample"]:,} registration rows; {args.views} view limit',flush=True)
    else:
        require(not args.continue_robot,'Continuation requires sealed staged fixed data')
        from .r11_runner import main as preflight
        flags=['--source',str(source),'--job',str(job),'--output-volume',str(root),'--external-only',
               '--layout','s04','--scenario','nominal','--surveys','2','--logical-windows','96','--anchors','4096',
               '--windows','4','--budget-windows','1000','--budget-rover-views','200']
        require(preflight(flags,preflight_only=True),'Fresh R12 admission held')
    if not args.run:
        print('Check only; no GPU acquisition started',flush=True)
        return
    require(os.getenv('GRAYMATTER_R12_MANUAL')=='1','Explicit operator launch required')
    os.environ.update(runtime_environment(root,True))
    from .r08_strict_mission import require_cuda
    require_cuda()
    if args.staged:
        manifest,ref,patches,adapter=prepare_staged(args.staged,job,source,args.reference_index,continuation=args.continue_robot)
        if args.continue_robot:
            rover(source,job,manifest,ref,patches,adapter,prior=args.staged,prior_index=args.reference_index)
        else:rover(source,job,manifest,ref,patches,adapter,views=args.views,seconds=args.seconds,wall=args.wall)
    else:
        from .r11_power import engineering
        from .r10_runner import fresh_fixed
        from .r10_index import build
        adapter=PoweredScene.load('s04');_,_,adapter.storage=configuration(output=root,external_only=True)
        adapter.power=dict(engineering(scenario='nominal'),verified_for_simulation=True,powered_scene_qualification=adapter.qualification)
        manifest,_=fresh_fixed(source,job,4,print,2,adapter.power,adapter)
        fixed=job/'fixed';fixed.mkdir();save(fixed/'run.json',manifest)
        ref,patches,sample,rows=build(manifest,fixed,print,probe=True,reserve_extra=PRIMARY_SPARE)
        del sample,rows
        save(job/'r12-request.json',dict(release='R12',scope='Fresh R12 autonomous measured run',source_hashes=source_hashes(),physical_dispatch=False))
        rover(source,job,manifest,ref,patches,adapter)
        from .r10_export import seal
        seal(job)


if __name__=='__main__':
    main()
