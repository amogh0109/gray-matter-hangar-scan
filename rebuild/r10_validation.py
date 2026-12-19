"""Bounded GPU rover validation over a staged, augmented measured map."""
import argparse
import hashlib
from pathlib import Path
import shutil
import time
import numpy as np
from .r08_capture import digest,save,require
from .r08_drive import physics,Hold,STOW_SCREEN
from .r08_strict_mission import require_cuda
from .r09_runner import SequenceInstrument
from .r09_robot_pass import StripController
from .r09_plan import PatchMission
from .r09_sensor import MR130
from .r09_store import Mobile,MODE
from .r08_optical import CFG,CONFIG,CAL
from .r10_incremental import load_prepared


class ValidationSensor(MR130):
    """Seal actual wrist bytes with fixed manifest identity, no uncomputed PLY hash."""
    def close(self,*,merge=False):
        require(not merge,'Short validation does not seal the full fixed PLY')
        if self.closed is not None:
            return self.closed
        report=dict(fixed_points=self.reference.n,mobile_points=self.total,
                    merged_points=self.reference.n+self.total,
                    fixed_manifest_sha256=self.reference.manifest.hex(),
                    sha256={'mobile.ply':Mobile(self.out,self.frames,self.total).digest()},
                    sensor=CFG,config_sha256=digest(CONFIG),optics_sha256=digest(CAL),
                    frames=self.frames,accepted_frames=sum(r['accepted'] for r in self.frames),
                    seed=self.seed,materialized=False,streamed=True,mobile_storage=MODE,
                    status='R10 short staged measured registration validation')
        save(self.out/'fusion.json',report)
        self.closed=report
        return report


def run(source,out,views=8,wall=240):
    require(6<=views<=12,'Operator-authorized short validation is 6–12 views')
    require_cuda()
    fixed=out/'fixed'
    motion=out/'motion'
    require(not motion.exists() and shutil.disk_usage(out).free>(8<<30)+250_000_000,
            'Need unused motion slot and actual capacity')
    manifest,reference,patches=load_prepared(out)
    require(digest(source)==manifest['upload_sha256'],'Changed validation upload')
    motion.mkdir()
    save(motion/'request.json',dict(fixed=str(fixed),fixed_sha256=digest(fixed/'run.json'),
        index_sha256=digest(fixed/'mission.npz'),reference_sha256=digest(fixed/'reference.npy'),
        backend='mujoco_warp.rays',ray_device='cuda:0',physical_dispatch=False,view_limit=views,
        source_hashes={p.name:digest(p) for p in (Path(__file__),Path(__file__).with_name('r10_incremental.py'),
            Path(__file__).with_name('r09_robot_pass.py'),Path(__file__).with_name('r09_sensor.py'))}))
    start=time.monotonic()
    def progress(message):
        text=f'{time.monotonic()-start:.2f}s {message}'
        print(text,flush=True)
        with (motion/'progress.log').open('a',encoding='utf8') as f:
            print(text,file=f)
    model,data,seats=physics(source)
    save(motion/'mobile-physics-seating.json',seats)
    io=SequenceInstrument(model,data,None)
    driver=io.motion
    require(not driver.events and driver.envelope['height_m']<=STOW_SCREEN and
            driver.envelope['radius_m']+.39<=1.1,'Unverified launch envelope')
    io.device=ValidationSensor(model,data,motion,fixed_dir=fixed,reference=reference,backend='mujoco_warp')
    log=dict(release='R10-validation',physical_dispatch=False,backend='mujoco_warp',
        warmup_s=600,limit_s=360.,view_limit=views,envelope=driver.envelope)
    def ready():
        return (time.monotonic()-start<wall and shutil.disk_usage(motion).free>(8<<30)+
                116_000_000+io.telemetry_bytes+len(driver.trace)*3000 and io.telemetry_bytes<384*1024**2)
    try:
        control=StripController(patches,io,log,progress,360.,views,mission_factory=PatchMission)
        log['status']=control.run(ready)
    except Hold as exc:
        log['status']='HOLD: '+str(exc)
    finally:
        log.update(trace=driver.trace,events=driver.events,stats=driver.stats,s300_counts=io.counts,
            s300_native_rays=io.navigation_rays,s300_ray_engine='mujoco_warp.rays',s300_ray_device='cuda:0',
            duration_s=float(data.time),wall_s=time.monotonic()-start)
        save(motion/'motion.json',log)
        if io.samples:
            np.savez_compressed(motion/'s300.npz',points=np.concatenate(io.samples),lengths=list(map(len,io.samples)))
        fusion=io.device.close()
        result=dict(status=log.get('status','exception'),fixed=fusion['fixed_points'],mobile=fusion['mobile_points'],
            merged=fusion['merged_points'],accepted=fusion['accepted_frames'],exposures=len(fusion['frames']),
            duration_s=log['duration_s'],wall_s=log['wall_s'],motion_events=len(log['events']),
            fixed_duration_s=manifest['duration_s'],scope='Short staged validation, fixed manifest not full PLY digest')
        save(motion/'mission-result.json',result)
        progress(result)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--views',type=int,default=8)
    p.add_argument('--wall',type=float,default=240.)
    a=p.parse_args()
    run(a.source,a.out,a.views,a.wall)
