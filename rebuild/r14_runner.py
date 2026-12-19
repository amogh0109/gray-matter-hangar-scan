"""R14 bounded measured-footprint mobile continuation and fresh rover entry."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import time

import numpy as np

from .r08_capture import digest, require, save
from .r08_drive import Hold, STOW_SCREEN
from .r08_registration import Reference
from .r09_runner import SequenceInstrument
from .r10_native_capture import FLOOR, PRIMARY_SPARE
from .r13_runner import preflight
from .r14_wrist_footprint import FootprintController
from .r14_wrist_support import build, save as save_support
from .r12_live import MR130


class Controller(FootprintController):
    def choose_job(self, reason):
        self.active.recovery_reference = self.io.device.reference
        self.active.recovery_keyframes = tuple(self.registrar.keyframes)
        return super().choose_job(reason)


def source_hashes():
    from .r13_runner import hashes
    result = hashes()
    for name in ('r14_runner', 'r14_wrist_footprint', 'r14_wrist_support'):
        result[name] = digest(Path(__file__).with_name(name + '.py'))
    return result


def measured_support(manifest, fixed, patches, sources, progress):
    from .r09_deficiency import predicted, shortlist
    from .r08_robot import REACH, DECK_Z
    from .r08_optical import FAR
    from .r08_mount import TOOL_T_OPTICAL
    # Screen by physical vertical reach only; actual routes, IK, visibility
    # and arm clearance are still independently checked before a view.
    reachable = patches['xyz'][:, 2] <= DECK_Z + REACH + FAR + np.linalg.norm(TOOL_T_OPTICAL[:3, 3])
    score, _, _ = predicted(patches, manifest)
    score[~reachable] = -np.inf
    if 'native_deficient' in patches:
        score[patches['native_deficient'] & reachable] += 100.
    ids = np.asarray(shortlist(patches, score, 128), int)
    ids = ids[np.isfinite(score[ids])]
    require(len(ids) > 0, 'No reachable supported native candidate')
    packet = build(manifest, patches, digest(fixed/'run.json'),
                   [Path(s['job']) for s in sources], anchor_ids=ids, progress=progress)
    save_support(fixed/'r14-native-support.npz', packet)
    progress(f'Confirmed {len(packet["probes"]):,} native local probes, '
             f'{np.count_nonzero(packet["distance_m"] > .003):,} unresolved after prior measured wrist support')
    return packet


def prepare(job, fixed, manifest, block, meta, sample, adapter, source, sources):
    from .merged_stream import header
    require(adapter.identity() == manifest['build_hashes'], 'Changed powered physical scene')
    job.mkdir()
    out = job/'fixed'
    out.mkdir()
    for name in ('run.json', 'mission.npz', 'fixed-index.json'):
        old = fixed/'fixed'/name
        shutil.copyfile(old, out/name)
        require(digest(old) == digest(out/name), 'Changed measured input')
    ref = Reference.__new__(Reference)
    ref.compact=True; ref.n=manifest['points']; ref.offset=len(header(ref.n)); ref.sha=block['sha256']
    ref.index=sample; ref.index.flags.writeable=False; ref.folder=out.resolve()
    ref.manifest=hashlib.sha256((out/'run.json').read_bytes()).digest(); ref.signature=ref._signature()
    ref.validate(out)
    with np.load(out/'mission.npz', allow_pickle=False) as data:
        patches = dict(data)
    require(int(patches['total']) == ref.n, 'Measured map row count changed')
    save(job/'r14-request.json', dict(release='R14', scope='Bounded staged engineering; fresh calibrated rover launch',
         original_fixed=str((fixed/'fixed').resolve()), fixed_manifest_sha256=digest(out/'run.json'),
         reference_index_sha256=meta['index_sha'], source_sha256=digest(source), prior_sources=sources,
         source_hashes=source_hashes(), physical_dispatch=False))
    return ref, patches


def rover(source, job, manifest, reference, patches, adapter, sources, remaining,
          *, view_limit=None, wall_limit=None):
    from .r11_mobile_energy import audit
    fixed=job/'fixed'
    motion=job/'motion'
    motion.mkdir()
    start=time.monotonic()
    def progress(message):
        line=f'{time.monotonic()-start:.2f}s {message}'
        print(line, flush=True)
        with (job/'progress.log').open('a', encoding='utf8') as out:
            out.write(line+'\n')
    packet=measured_support(manifest, fixed, patches, sources, progress)
    request=dict(release='R14', fixed=str(fixed.resolve()), fixed_sha256=digest(fixed/'run.json'),
                 index_sha256=digest(fixed/'mission.npz'), fixed_index_sha256=digest(fixed/'fixed-index.json'),
                 measured_support_sha256=digest(fixed/'r14-native-support.npz'), source_hashes=source_hashes(),
                 backend='mujoco_warp.rays', ray_device='cuda:0', physical_dispatch=False,
                 hardware_profile=manifest['hardware_profile'], physical_scene_hashes=manifest['build_hashes'])
    save(motion/'request.json', request)
    model,data,seats=adapter.mobile(source)
    save(motion/'mobile-physics-seating.json', seats)
    io=SequenceInstrument(model,data,None)
    driver=io.motion
    require(not driver.events and driver.envelope['height_m'] <= STOW_SCREEN and
            driver.envelope['radius_m']+.39 <= 1.1, 'Unverified mobile launch envelope')
    io.device=MR130(model,data,motion,fixed_dir=fixed,reference=reference,backend='mujoco_warp')
    prior_seconds=sum(s['duration_s'] for s in sources)
    prior_points=sum(s['points'] for s in sources)
    prior_exposures=sum(s['exposures'] for s in sources)
    log=dict(release='R14', physical_dispatch=False, backend='mujoco_warp', ray_device='cuda:0',
             warmup_s=600, limit_s=remaining, view_limit=view_limit, envelope=driver.envelope,
             prior_rover_s=prior_seconds, fresh_calibrated_launch=True)
    wall_start=time.monotonic()
    def ready():
        return (not (job/'stop.request').exists() and
                (wall_limit is None or time.monotonic()-wall_start<wall_limit) and
                shutil.disk_usage('C:/').free>=FLOOR and
                shutil.disk_usage(motion).free>FLOOR+PRIMARY_SPARE+116_000_000+
                io.telemetry_bytes+len(driver.trace)*3000 and io.telemetry_bytes<384*1024**2)
    try:
        require(ready(), 'Reserve unavailable before mobile launch')
        controller=Controller(patches,io,log,progress,remaining,view_limit)
        controller.install_support(packet)
        log['status']=controller.run(ready)
    except Hold as exc:
        log['status']='HOLD: '+str(exc)
    finally:
        log.update(trace=driver.trace, events=driver.events, stats=driver.stats, s300_counts=io.counts,
                   s300_native_rays=io.navigation_rays,s300_ray_engine='mujoco_warp.rays',s300_ray_device='cuda:0',
                   duration_s=float(data.time), wall_s=time.monotonic()-wall_start,
                   remaining_native_probes=int(np.count_nonzero(packet['distance_m']>.003)))
        save(motion/'motion.json',log)
        if io.samples:
            np.savez_compressed(motion/'s300.npz',points=np.concatenate(io.samples),lengths=list(map(len,io.samples)))
        fusion=io.device.close(merge=False)
        energy=audit(manifest['duration_s'],float(data.time),len(fusion['frames']))
        if sources:
            energy['continuation_cumulative_model']=audit(manifest['duration_s'],prior_seconds+float(data.time),
                                                           prior_exposures+len(fusion['frames']))
        save(motion/'mobile-energy.json',energy)
        result=dict(release='R14',status=log.get('status','exception'),fixed=fusion['fixed_points'],
                    mobile=fusion['mobile_points'],merged=fusion['merged_points'],accepted=fusion['accepted_frames'],
                    exposures=len(fusion['frames']),duration_s=log['duration_s'],wall_s=log['wall_s'],
                    motion_events=len(driver.events),fixed_duration_s=manifest['duration_s'],physical_dispatch=False,
                    mobile_energy=energy,scope='Staged engineering with fresh calibrated rover' if sources else 'Fresh mission')
        save(motion/'mission-result.json',result)
        if sources:
            save(job/'continuation-manifest.json',dict(release='R14',scope=result['scope'],
                 fixed_manifest_sha256=digest(fixed/'run.json'),fixed_points=fusion['fixed_points'],
                 prior_sources=sources,prior_mobile_points=prior_points,new_fusion_sha256=digest(motion/'fusion.json'),
                 new_mobile_sha256=fusion['sha256']['mobile.ply'],new_mobile_points=fusion['mobile_points'],
                 union_points=fusion['fixed_points']+prior_points+fusion['mobile_points'],physical_dispatch=False,
                 independent_union_assessment='pending'))
        progress(result)
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('fixed','reference-index','source','job'):
        p.add_argument('--'+key,type=Path,required=True)
    p.add_argument('--prior-continuation',type=Path,action='append',required=True)
    p.add_argument('--run',action='store_true')
    a=p.parse_args()
    fixed=a.fixed.resolve();job=a.job.resolve();source=a.source.resolve(strict=True)
    manifest,block,meta,sample,adapter,sources,budget=preflight(fixed,a.prior_continuation,a.reference_index,source,job)
    if not a.run:
        print('Read-only check; no acquisition started')
        return
    from .r08_strict_mission import require_cuda
    require_cuda()
    ref,patches=prepare(job,fixed,manifest,block,meta,sample,adapter,source,sources)
    rover(source,job,manifest,ref,patches,adapter,sources,min(budget,240.),view_limit=4,wall_limit=240.)


if __name__=='__main__':
    main()
