"""R09 isolated, CUDA-only strip capture on an immutable fixed measurement set."""
import argparse
from pathlib import Path
import hashlib
import json
import os
import shutil
import time
import numpy as np

from .r08_capture import digest, save, require
from .r08_strict_mission import require_cuda, validate_fixed
from .r08_registration import Reference
from .r08_compact import take_xyz
from .r08_fixed import header
from .r08_drive import Instrument, physics, Hold, STOW_SCREEN
from .r09_plan import PatchMission

FIXED=Path('D:/GrayMatter-runs/mjwarp08')
PREPARED=Path('F:/GrayMatter-runs/solution-lab-r09-prepared')
SAMPLE=Path('F:/GrayMatter-runs/solution-lab-r08/gpu-single-20261218')
FLOOR=8<<30


def checked_inputs(source,prepared=PREPARED):
    run=validate_fixed(source,FIXED)
    receipt=json.loads((prepared/'preparation.json').read_bytes())
    summary=json.loads((FIXED/'combined/summary.json').read_bytes())
    require(receipt['fixed_sha256']==digest(FIXED/'combined/run.json')
            and receipt['map_sha256']==digest(FIXED/'mission.npz')
            and receipt['patch_sha256']==digest(prepared/'mission.npz')
            and receipt['sample_sha256']==digest(SAMPLE/'scan.ply'),'Changed fixed or planning evidence')
    # The previous measured index builder verified the complete fixed digest.
    # The registration view is the identical deterministic stride, not a
    # substituted fixed cloud. Check its association with native measured rows.
    n=receipt['sample_count']
    stride=receipt['stride']
    require(n==(run['points']+stride-1)//stride and stride==(run['points']+11999999)//12000000,
            'Unexpected registration index stride')
    with (SAMPLE/'scan.ply').open('rb') as f:
        require(f.read(len(header(n)))==header(n),'Registration sample PLY header')
    mm=np.memmap(SAMPLE/'scan.ply',dtype='<f4',mode='r',offset=len(header(n)),shape=(n,3))
    sample_ids=np.linspace(0,n-1,160,dtype=int)
    np.testing.assert_array_equal(mm[sample_ids],take_xyz(FIXED/'combined',sample_ids*stride))
    index=Reference.__new__(Reference)
    index.compact=True
    index.n=run['points']
    index.offset=len(header(index.n))
    index.sha=summary['files']['scan.ply']
    index.index=mm[np.argsort(mm[:,0])]
    del mm
    index.index.flags.writeable=False
    index.folder=(FIXED/'combined').resolve()
    index.manifest=hashlib.sha256((index.folder/'run.json').read_bytes()).digest()
    index.signature=index._signature()
    index.validate(index.folder)
    with np.load(prepared/'mission.npz',allow_pickle=False) as f:
        patches=dict(f)
    require(len(patches['rows'])==receipt['patches'] and int(patches['total'])==run['points'],
            'Prepared patch index mismatch')
    return run,receipt,index,patches


class SequenceInstrument(Instrument):
    def exposure_sequence(self,t,optical,uncertainty,base_pose,registrar):
        if not self.motion.stationary:
            raise Hold('Capture requires stationary robot')
        record=self.device.capture_covariance(t,optical,settled_s=1.,registrar=registrar,base_pose=base_pose)
        return record,self.device.last_world_xyz


def run(source,out,views=None,wall_limit=None,prepared=PREPARED):
    from .r09_robot_pass import StripController
    from .r09_sensor import MR130
    require_cuda()
    source=source.resolve(strict=True)
    out=out.resolve()
    require(not out.exists() and out.parent.is_dir() and out.drive.upper()=='F:',
            'Choose a new F drive output directory')
    require(shutil.disk_usage(out.parent).free>=FLOOR+150_000_000,'Not enough protected F capacity')
    require(shutil.disk_usage(FIXED).free>=FLOOR,'Fixed primary storage below floor')
    start=time.monotonic()
    fixed,receipt,reference,index=checked_inputs(source,prepared)
    limit=240. if views is not None else 43200-fixed['duration_s']
    out.mkdir()
    components=('r09_runner.py','r09_plan.py','r09_deficiency.py','r09_density_probe.py',
                'r09_robot_pass.py','r09_registration.py','r09_sensor.py','r09_store.py',
                'r08_drive.py','r08_motion.py','r08_guard.py','r08_wrist_mjwarp.py','mobile_physics.py')
    source_hashes={name:digest(Path(__file__).with_name(name)) for name in components}
    # Only references to the immutable fixed inputs, no mobile R08 rows are imported.
    save(out/'request.json',dict(fixed_receipt=receipt,prepared=str(prepared.resolve()),
        backend='mujoco_warp.rays',ray_device='cuda:0',
        layout=fixed['layout'],simulation_only=True,view_limit=views,wall_limit=wall_limit,
        source_hashes=source_hashes,
        fixed_points=fixed['points'],fixed_duration_s=fixed['duration_s'],
        catalogue_rover_ceiling_s=43200,loaded_runtime_s=None,charge_s=None))
    model,data,seats=physics(source)
    save(out/'mobile-physics-seating.json',seats)
    io=SequenceInstrument(model,data,None)
    driver=io.motion
    if driver.events or driver.envelope['height_m']>STOW_SCREEN or driver.envelope['radius_m']+.39>1.1:
        raise Hold('Unverified launch envelope')
    io.device=MR130(model,data,out,fixed_dir=FIXED/'combined',reference=reference,backend='mujoco_warp')
    log=dict(release='R09',physical_dispatch=False,backend='mujoco_warp',ray_device='cuda:0',
             warmup_s=600,limit_s=limit,view_limit=views,wall_limit=wall_limit,envelope=driver.envelope)
    def progress(message):
        text=f'{time.monotonic()-start:.2f}s {message}'
        print(text,flush=True)
        with (out/'progress.log').open('a',encoding='utf8') as f:
            print(text,file=f)
    def ready():
        if wall_limit is not None and time.monotonic()-start>wall_limit:
            return False
        # Worst-case uncompressed native depth/IDs and pending held telemetry.
        return (shutil.disk_usage(FIXED).free>=FLOOR and
                shutil.disk_usage(out).free>FLOOR+41_000_000+75_000_000+
                io.telemetry_bytes+len(driver.trace)*3000 and io.telemetry_bytes<384*1024**2)
    try:
        control=StripController(index,io,log,progress,limit,views,mission_factory=PatchMission)
        log['status']=control.run(ready)
    except Hold as exc:
        log['status']='HOLD: '+str(exc)
    finally:
        log.update(trace=driver.trace,events=driver.events,stats=driver.stats,
            s300_counts=io.counts,s300_native_rays=io.navigation_rays,s300_ray_engine='mujoco_warp.rays',
            s300_ray_device='cuda:0',duration_s=float(data.time),wall_s=time.monotonic()-start)
        save(out/'motion.json',log)
        if io.samples:
            np.savez_compressed(out/'s300.npz',points=np.concatenate(io.samples),lengths=list(map(len,io.samples)))
        fusion=io.device.close(merge=False)
        result=dict(status=log.get('status','exception'),fixed=fusion['fixed_points'],mobile=fusion['mobile_points'],
                    merged=fusion['merged_points'],accepted=fusion['accepted_frames'],exposures=len(fusion['frames']),
                    duration_s=log['duration_s'],wall_s=log['wall_s'],motion_events=len(log['events']),
                    fixed_duration_s=fixed['duration_s'],scope='GPU engineering simulation; loaded power unverified')
        save(out/'mission-result.json',result)
        print(json.dumps(result,indent=2),flush=True)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--views',type=int)
    p.add_argument('--wall-limit',type=float)
    p.add_argument('--prepared',type=Path,default=PREPARED)
    a=p.parse_args()
    if a.views is None and os.getenv('GRAYMATTER_R09_MANUAL')!='1':
        p.error('Use the manual R09 launcher for the complete run')
    run(a.source,a.out,a.views,a.wall_limit,a.prepared)
