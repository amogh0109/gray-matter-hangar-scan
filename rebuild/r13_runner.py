"""Corrected same-layout rover restart; never repeats the completed fixed scans."""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import time

import numpy as np

from .r08_capture import digest,require,save
from .r08_registration import Reference
from .r08_drive import Hold,STOW_SCREEN
from .r09_runner import SequenceInstrument
from .r10_native_capture import FLOOR,PRIMARY_SPARE
from .r12_runner import staged_inputs,read
from .r13_prior_support import verify_sources,seed


HERE=Path(__file__).resolve().parent
FILES=('r13_runner','r13_prior_support','r13_live','r13_mobile_recovery',
       'r13_recovery_support','r12_live','r12_sensor','r12_registration','r12_navigation_state','r12_mobile_recovery','r09_registration','r09_sensor',
       'r09_robot_pass','r11_active_localization','r08_drive','r08_motion','r08_guard','r08_wrist_mjwarp')


def hashes():return {name:digest(HERE/(name+'.py')) for name in FILES if (HERE/(name+'.py')).is_file()}


def preflight(fixed,continuations,index,source,job):
    from .r11_storage import configuration
    configuration(output=job.parent,external_only=True)
    require(not job.exists() and shutil.disk_usage(job.parent).free>FLOOR+PRIMARY_SPARE+250_000_000,
            'New external job must preserve volume reserve')
    require(shutil.disk_usage('C:/').free>=FLOOR,'System volume below protected reserve')
    manifest,block,meta,p,adapter=staged_inputs(fixed,index,source)
    sources=verify_sources(fixed,continuations)
    elapsed=sum(s['duration_s'] for s in sources)
    remaining=43200-manifest['duration_s']-elapsed
    require(remaining>12,'No cumulative modeled mobile time remains')
    points=sum(s['points'] for s in sources)
    print(f'R13 measured-map check: {manifest["points"]:,} fixed rows, {meta["sample"]:,} measured registration rows; '
          f'{sum(s["accepted"] for s in sources)} previous accepted views, {points:,} prior wrist points; '
          f'{remaining:.2f}s cumulative modeled rover time remaining.',flush=True)
    return manifest,block,meta,p,adapter,sources,remaining


def prepare(job,fixed,manifest,block,meta,p,adapter,sources,source):
    from .merged_stream import header
    require(adapter.identity()==manifest['build_hashes'],'Changed powered scene source set before restart')
    job.mkdir();out=job/'fixed';out.mkdir()
    for name in ('run.json','mission.npz','fixed-index.json'):
        src=fixed/'fixed'/name
        shutil.copyfile(src,out/name)
        require(digest(src)==digest(out/name),'Changed copied measured map')
    ref=Reference.__new__(Reference);ref.compact=True;ref.n=manifest['points'];ref.offset=len(header(ref.n));ref.sha=block['sha256']
    ref.index=p;ref.index.flags.writeable=False;ref.folder=out.resolve()
    ref.manifest=hashlib.sha256((out/'run.json').read_bytes()).digest();ref.signature=ref._signature();ref.validate(out)
    with np.load(out/'mission.npz',allow_pickle=False) as z: patches=dict(z)
    require(int(patches['total'])==ref.n,'Changed measured navigation count')
    save(job/'r13-request.json',dict(release='R13',scope='Fresh calibrated rover restart with same fixed and prior accepted wrist evidence',
        original_fixed=str((fixed/'fixed').resolve()),fixed_manifest_sha256=digest(out/'run.json'),index_sha256=meta['index_sha'],
        source_sha256=digest(source),prior_sources=sources,source_hashes=hashes(),physical_dispatch=False))
    return ref,patches


def rover(source,job,manifest,reference,patches,adapter,sources,remaining):
    from .r13_live import MR130,Controller
    from .r11_mobile_energy import audit
    fixed=job/'fixed';motion=job/'motion';motion.mkdir()
    save(motion/'request.json',dict(release='R13',fixed=str(fixed.resolve()),fixed_sha256=digest(fixed/'run.json'),
         index_sha256=digest(fixed/'mission.npz'),fixed_index_sha256=digest(fixed/'fixed-index.json'),
         source_hashes=hashes(),backend='mujoco_warp.rays',ray_device='cuda:0',physical_dispatch=False,
         hardware_profile=manifest['hardware_profile'],physical_scene_hashes=manifest['build_hashes']))
    started=time.monotonic()
    def progress(message):
        line=f'{time.monotonic()-started:.2f}s {message}'
        print(line,flush=True)
        with (job/'progress.log').open('a',encoding='utf8') as f:f.write(line+'\n')
    progress('Starting corrected R13 rover in recorded powered S04 physical scene; no fixed rescan')
    model,data,seats=adapter.mobile(source);save(motion/'mobile-physics-seating.json',seats)
    io=SequenceInstrument(model,data,None);driver=io.motion
    require(not driver.events and driver.envelope['height_m']<=STOW_SCREEN and
            driver.envelope['radius_m']+.39<=1.1,'Unverified mobile launch envelope')
    io.device=MR130(model,data,motion,fixed_dir=fixed,reference=reference,backend='mujoco_warp')
    prior_seconds=sum(s['duration_s'] for s in sources);prior_points=sum(s['points'] for s in sources)
    prior_exposures=sum(s['exposures'] for s in sources)
    log=dict(release='R13',physical_dispatch=False,backend='mujoco_warp',ray_device='cuda:0',warmup_s=600,
             limit_s=remaining,view_limit=None,envelope=driver.envelope,prior_rover_s=prior_seconds,fresh_calibrated_launch=True)
    def ready():
        return (not (job/'stop.request').exists() and shutil.disk_usage('C:/').free>=FLOOR and
                shutil.disk_usage(motion).free>FLOOR+PRIMARY_SPARE+116_000_000+
                io.telemetry_bytes+len(driver.trace)*3000 and io.telemetry_bytes<384*1024**2)
    try:
        require(ready(),'Reserve unavailable before mobile launch')
        controller=Controller(patches,io,log,progress,remaining,None)
        support=seed(controller.mission,sources,progress);save(job/'prior-wrist-support.json',support)
        log['prior_wrist_support']=support
        progress(f"Historical support sealed: {support['accepted_frames']} accepted views; {support['confirmed_fixed_witness_patches']} measured witness patches")
        log['status']=controller.run(ready)
        if (job/'stop.request').exists():log['operator_stop_requested']=True
    except Hold as exc:
        log['status']='HOLD: '+str(exc)
    finally:
        log.update(trace=driver.trace,events=driver.events,stats=driver.stats,s300_counts=io.counts,
                   s300_native_rays=io.navigation_rays,s300_ray_engine='mujoco_warp.rays',s300_ray_device='cuda:0',
                   duration_s=float(data.time),wall_s=time.monotonic()-started)
        save(motion/'motion.json',log)
        if io.samples:np.savez_compressed(motion/'s300.npz',points=np.concatenate(io.samples),lengths=list(map(len,io.samples)))
        fusion=io.device.close(merge=False)
        energy=audit(manifest['duration_s'],float(data.time),len(fusion['frames']))
        energy['continuation_cumulative_model']=audit(manifest['duration_s'],prior_seconds+float(data.time),prior_exposures+len(fusion['frames']))
        save(motion/'mobile-energy.json',energy)
        result=dict(release='R13',status=log.get('status','exception'),fixed=fusion['fixed_points'],mobile=fusion['mobile_points'],
                    merged=fusion['merged_points'],accepted=fusion['accepted_frames'],exposures=len(fusion['frames']),
                    duration_s=log['duration_s'],wall_s=log['wall_s'],motion_events=len(log['events']),
                    fixed_duration_s=manifest['duration_s'],physical_dispatch=False,mobile_energy=energy,
                    scope='Fresh calibrated rover restart with previous accepted measured support; no uninterrupted physics resume')
        save(motion/'mission-result.json',result)
        save(job/'continuation-manifest.json',dict(release='R13',scope=result['scope'],fixed_manifest_sha256=digest(fixed/'run.json'),
            fixed_points=fusion['fixed_points'],prior_sources=sources,prior_mobile_points=prior_points,
            new_fusion_sha256=digest(motion/'fusion.json'),new_mobile_sha256=fusion['sha256']['mobile.ply'],
            new_mobile_points=fusion['mobile_points'],union_points=fusion['fixed_points']+prior_points+fusion['mobile_points'],
            physical_dispatch=False,independent_union_assessment='pending'))
        progress(result)
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('fixed','reference-index','source','job'):p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--prior-continuation',type=Path,action='append',required=True)
    p.add_argument('--run',action='store_true',help='Explicit authorized staged mobile acquisition, otherwise host check')
    a=p.parse_args();fixed=a.fixed.resolve();job=a.job.resolve();source=a.source.resolve(strict=True)
    values=preflight(fixed,a.prior_continuation,a.reference_index,source,job)
    if not a.run:print('Check only; no GPU acquisition started',flush=True);return
    require(os.getenv('GRAYMATTER_R13_RESTART_AUTHORIZED')=='1','Explicit restart authorization required')
    require(all((HERE/(name+'.py')).is_file() for name in FILES),'Incomplete corrected successor interfaces')
    from .r08_strict_mission import require_cuda
    require_cuda()
    manifest,block,meta,sample,adapter,sources,remaining=values
    ref,patches=prepare(job,fixed,manifest,block,meta,sample,adapter,sources,source)
    rover(source,job,manifest,ref,patches,adapter,sources,remaining)


if __name__=='__main__':main()
