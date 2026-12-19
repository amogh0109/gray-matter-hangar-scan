"""R15 rover-only continuation on verified same-scene native measurements."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import time

import numpy as np

from .r08_capture import digest, require, save
from .r08_drive import Hold, STOW_SCREEN
from .r08_registration import Reference
from .r09_runner import SequenceInstrument
from .r10_native_capture import FLOOR, PRIMARY_SPARE
from .r13_runner import preflight
from .r14_wrist_support import load as load_support, save as save_support
from .r15_native_support import add_archive
from .r15_live import MR130


def hashes():
    from .r14_runner import source_hashes
    result=source_hashes()
    root=Path(__file__).parent
    for path in sorted(root.glob('r15_*.py')):
        result[path.stem]=digest(path)
    return result


def prepare(job, fixed, manifest, block, meta, sample, adapter, source, sources):
    from .merged_stream import header
    require(adapter.identity()==manifest['build_hashes'] and manifest['layout_variant']=='s04' and
            len(manifest['installed_ids'])==15, 'Changed fixed layout or physical source before restart')
    job.mkdir();out=job/'fixed';out.mkdir()
    for name in ('run.json','mission.npz','fixed-index.json'):
        previous=fixed/'fixed'/name
        shutil.copyfile(previous,out/name)
        require(digest(previous)==digest(out/name),'Changed copied measured map')
    ref=Reference.__new__(Reference)
    ref.compact=True;ref.n=manifest['points'];ref.offset=len(header(ref.n));ref.sha=block['sha256']
    ref.index=sample;ref.index.flags.writeable=False;ref.folder=out.resolve()
    ref.manifest=hashlib.sha256((out/'run.json').read_bytes()).digest();ref.signature=ref._signature()
    ref.validate(out)
    with np.load(out/'mission.npz',allow_pickle=False) as f:
        patches=dict(f)
    require(int(patches['total'])==ref.n,'Changed measured map count')
    save(job/'r15-request.json',dict(release='R15',scope='Rover-only same-scene engineering continuation, fresh calibrated launch',
         original_fixed=str((fixed/'fixed').resolve()),fixed_manifest_sha256=digest(out/'run.json'),
         reference_index_sha256=meta['index_sha'],source_sha256=digest(source),prior_sources=sources,
         source_hashes=hashes(),physical_dispatch=False))
    return ref,patches


def verify_packet(packet_path,receipt_path,manifest,fixed,patches,sources,progress):
    receipt=json.loads(receipt_path.read_bytes())
    packet_sha=digest(packet_path)
    require(receipt['support_sha256']==packet_sha,'Changed measured-only support packet')
    packet=load_support(packet_path,digest(fixed/'run.json'))
    expected={str(Path(s['job']).resolve()):s for s in sources}
    old=packet['archive_sources']
    require(len({str(Path(r['job']).resolve()) for r in old})==len(old),'Duplicate prior support sources')
    for record in old:
        key=str(Path(record['job']).resolve())
        require(key in expected and record['fusion_sha256']==expected[key]['fusion_sha256'] and
                record['accepted']==expected[key]['accepted'],'Changed or unrelated wrist support archive')
    missing=[Path(k) for k in expected if k not in {str(Path(s['job']).resolve()) for s in old}]
    if missing:
        add_archive(packet,missing,digest(fixed/'run.json'),progress)
    required=('probes','normals','patch_index','fixed_distance_m','distance_m')
    require(all(k in packet for k in required) and len(packet['probes'])>0,'Invalid native measured support')
    n=len(packet['probes'])
    require(packet['probes'].shape==(n,3) and packet['normals'].shape==(n,3) and
            packet['patch_index'].shape==(n,) and np.all(packet['patch_index']>=0) and
            np.all(packet['patch_index']<len(patches['rows'])) and
            np.isfinite(packet['probes']).all() and np.isfinite(packet['normals']).all() and
            packet['fixed_distance_m'].shape==(n,) and packet['distance_m'].shape==(n,) and
            np.isfinite(packet['fixed_distance_m']).all() and np.isfinite(packet['distance_m']).all() and
            np.all(packet['distance_m']>=0) and np.all(packet['distance_m']<=packet['fixed_distance_m']+1e-10),
            'Nonfinite or inconsistent native planning support')
    return packet,packet_sha


def rover(source,job,manifest,reference,patches,adapter,sources,remaining,packet,packet_sha,
          *,view_limit=None,wall_limit=None):
    from .r11_mobile_energy import audit
    from .r15_wrist_reach import ReachFootprintController

    class Controller(ReachFootprintController):
        def choose_job(self,reason):
            self.active.recovery_reference=self.io.device.reference
            self.active.recovery_keyframes=tuple(self.registrar.keyframes)
            return super().choose_job(reason)
    fixed=job/'fixed';motion=job/'motion';motion.mkdir()
    start=time.monotonic()
    def progress(message):
        line=f'{time.monotonic()-start:.2f}s {message}'
        print(line,flush=True)
        with (job/'progress.log').open('a',encoding='utf8') as file:file.write(line+'\n')
    initial=int(np.count_nonzero(packet['distance_m']>.003))
    save_support(fixed/'r15-native-support.npz',packet)
    save(motion/'request.json',dict(release='R15',fixed=str(fixed.resolve()),fixed_sha256=digest(fixed/'run.json'),
         index_sha256=digest(fixed/'mission.npz'),fixed_index_sha256=digest(fixed/'fixed-index.json'),
         measured_support_sha256=digest(fixed/'r15-native-support.npz'),support_input_sha256=packet_sha,
         source_hashes=hashes(),backend='mujoco_warp.rays',ray_device='cuda:0',physical_dispatch=False,
         hardware_profile=manifest['hardware_profile'],physical_scene_hashes=manifest['build_hashes']))
    model,data,seats=adapter.mobile(source);save(motion/'mobile-physics-seating.json',seats)
    io=SequenceInstrument(model,data,None);driver=io.motion
    require(not driver.events and driver.envelope['height_m']<=STOW_SCREEN and
            driver.envelope['radius_m']+.39<=1.1,'Unverified mobile launch envelope')
    io.device=MR130(model,data,motion,fixed_dir=fixed,reference=reference,backend='mujoco_warp')
    prior_seconds=sum(s['duration_s'] for s in sources);prior_points=sum(s['points'] for s in sources)
    prior_exposures=sum(s['exposures'] for s in sources)
    log=dict(release='R15',physical_dispatch=False,backend='mujoco_warp',ray_device='cuda:0',warmup_s=600,
             limit_s=remaining,view_limit=view_limit,envelope=driver.envelope,prior_rover_s=prior_seconds,
             fresh_calibrated_launch=True,initial_native_probes=initial)
    wall_start=time.monotonic()
    def ready():
        return (not (job/'stop.request').exists() and
                (wall_limit is None or time.monotonic()-wall_start<wall_limit) and
                shutil.disk_usage('C:/').free>=FLOOR and
                shutil.disk_usage(motion).free>FLOOR+PRIMARY_SPARE+116_000_000+
                io.telemetry_bytes+len(driver.trace)*3000 and io.telemetry_bytes<384*1024**2)
    try:
        require(ready(),'Reserve unavailable before mobile launch')
        controller=Controller(patches,io,log,progress,remaining,view_limit)
        controller.install_support(packet)
        log['status']=controller.run(ready)
    except Hold as exc:
        log['status']='HOLD: '+str(exc)
    finally:
        log.update(trace=driver.trace,events=driver.events,stats=driver.stats,s300_counts=io.counts,
                   s300_native_rays=io.navigation_rays,s300_ray_engine='mujoco_warp.rays',s300_ray_device='cuda:0',
                   duration_s=float(data.time),wall_s=time.monotonic()-wall_start,
                   remaining_native_probes=int(np.count_nonzero(packet['distance_m']>.003)))
        save(motion/'motion.json',log)
        if io.samples:np.savez_compressed(motion/'s300.npz',points=np.concatenate(io.samples),
                                           lengths=list(map(len,io.samples)))
        fusion=io.device.close(merge=False)
        energy=audit(manifest['duration_s'],float(data.time),len(fusion['frames']))
        energy['continuation_cumulative_model']=audit(manifest['duration_s'],prior_seconds+float(data.time),
                                                       prior_exposures+len(fusion['frames']))
        save(motion/'mobile-energy.json',energy)
        result=dict(release='R15',status=log.get('status','exception'),fixed=fusion['fixed_points'],
                    mobile=fusion['mobile_points'],merged=fusion['merged_points'],accepted=fusion['accepted_frames'],
                    exposures=len(fusion['frames']),duration_s=log['duration_s'],wall_s=log['wall_s'],
                    motion_events=len(driver.events),fixed_duration_s=manifest['duration_s'],physical_dispatch=False,
                    mobile_energy=energy,scope='Same-scene staged engineering; fresh calibrated rover')
        save(motion/'mission-result.json',result)
        save(job/'continuation-manifest.json',dict(release='R15',scope=result['scope'],
             fixed_manifest_sha256=digest(fixed/'run.json'),fixed_points=fusion['fixed_points'],prior_sources=sources,
             prior_mobile_points=prior_points,new_fusion_sha256=digest(motion/'fusion.json'),
             new_mobile_sha256=fusion['sha256']['mobile.ply'],new_mobile_points=fusion['mobile_points'],
             union_points=fusion['fixed_points']+prior_points+fusion['mobile_points'],physical_dispatch=False,
             independent_union_assessment='pending'))
        progress(result)
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('fixed','reference-index','source','job','support','support-receipt'):
        p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--prior-continuation',type=Path,action='append',required=True)
    p.add_argument('--run-short',action='store_true',help='Exclusive bounded validation')
    p.add_argument('--manual-worker',action='store_true',help=argparse.SUPPRESS)
    p.add_argument('--manual',action='store_true',help='Operator manually starts the long continuation')
    a=p.parse_args()
    require(sum((a.run_short,a.manual_worker,a.manual))<=1,'Select one explicit acquisition mode')
    fixed=a.fixed.resolve();job=a.job.resolve();source=a.source.resolve(strict=True)
    manifest,block,meta,sample,adapter,sources,remaining=preflight(fixed,a.prior_continuation,a.reference_index,source,job)
    require(len(manifest['installed_ids'])==15 and manifest['layout_variant']=='s04',
            'Only the existing 15-head powered S04 scene is eligible')
    if a.manual:
        require(sys.stdin.isatty(),'The operator starts the manual long mission from a terminal')
        import subprocess
        from .r10_manual import GPU,ROOT
        from .r11_storage import runtime_environment
        env=runtime_environment(job.parent,True);env['GRAYMATTER_R15_MANUAL']='1'
        args=[arg for arg in sys.argv[1:] if arg!='--manual']
        subprocess.run([str(GPU),'-B','-u','-m','rebuild.r15_runner',*args,'--manual-worker'],
                       cwd=ROOT,env=env,check=True)
        return
    with np.load(fixed/'fixed/mission.npz',allow_pickle=False) as z: patches=dict(z)
    packet,packet_sha=verify_packet(a.support,a.support_receipt,manifest,fixed/'fixed',patches,sources,print)
    print(f'R15 support verified: {len(packet["probes"]):,} planning probes; '
          f'{np.count_nonzero(packet["distance_m"]>.003):,} unresolved.',flush=True)
    if not (a.run_short or a.manual_worker):
        print('Read-only check; no acquisition started');return
    require(a.run_short or os.getenv('GRAYMATTER_R15_MANUAL')=='1','Manual operator authorization required')
    from .r08_strict_mission import require_cuda
    require_cuda()
    ref,patches=prepare(job,fixed,manifest,block,meta,sample,adapter,source,sources)
    if a.run_short:remaining=min(remaining,420.)
    rover(source,job,manifest,ref,patches,adapter,sources,remaining,packet,packet_sha,
          view_limit=6 if a.run_short else None,wall_limit=240. if a.run_short else None)


if __name__=='__main__':
    main()
