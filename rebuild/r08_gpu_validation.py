"""One short, isolated GPU sensor integration validation. Never launches the final job."""
import argparse
import json
from pathlib import Path
import shutil
import time
import hashlib

import numpy as np
from .r08_strict_mission import require_cuda,validate_fixed
from .r08_capture import save,digest
from .r08_compact import _spans,_projection,load,retained_path,EVIDENCE
from .r08_fixed import header
from .r08_drive import physics,Instrument,Controller,Hold,STOW_SCREEN
from .r08_sensor import MR130

FLOOR=8<<30


def measured_index(combined,out,run):
    """Registration-only sample at the production reference stride; original fixed files untouched."""
    stride=(run['points']+11999999)//12000000
    count=(run['points']+stride-1)//stride
    written=0
    with (out/'scan.ply').open('xb') as f:
        f.write(header(count))
        for folder,span in _spans(combined,load(combined)):
            emit=_projection(folder,span)
            mm=np.memmap(retained_path(folder,span),dtype=EVIDENCE,mode='r')
            ids=np.arange(-span['offset']%stride,span['points'],stride,dtype=np.int64)
            for i in range(0,len(ids),150000):
                rows=emit(mm[ids[i:i+150000]].copy())
                f.write(rows)
                written+=len(rows)
            del mm
            print('Reference station',span['id'],'rows',written,flush=True)
    if written!=count:
        raise ValueError('Reference sample length')
    return count,stride


def run(source,fixed,prepared,out):
    start=time.monotonic()
    require_cuda()
    if out.exists() or shutil.disk_usage(out.parent).free<FLOOR+450_000_000:
        raise ValueError('Need unused validation destination and F: headroom')
    run=validate_fixed(source,fixed)
    out.mkdir()
    count,stride=measured_index(fixed/'combined',out,run)
    save(out/'run.json',dict(points=count,stations=run['stations'],acquisition=run['acquisition'],
         validation_only=True,source_sha256=digest(fixed/'combined/run.json'),reference_stride=stride,
         full_fixed_count=run['points'],map_sha256=digest(prepared/'mission.npz')))
    with np.load(prepared/'mission.npz',allow_pickle=False) as file:
        index=dict(file)
    if int(index['total'])!=run['points']:
        raise ValueError('Fixed map count')
    m,d,seats=physics(source)
    save(out/'mobile-physics-seating.json',seats)
    io=Instrument(m,d,None)
    driver=io.motion
    if driver.events or driver.envelope['height_m']>STOW_SCREEN or driver.envelope['radius_m']+.39>1.1:
        raise Hold('Launch envelope failed')
    io.device=MR130(m,d,out,backend='mujoco_warp')
    log=dict(validation_only=True,backend='mujoco_warp',physical_dispatch=False,limit_s=160,
             view_limit=1,ray_policy='cuda-only',full_fixed_count=run['points'])
    # Keep the host safety guards and authentic full-resolution sensor calls.
    # A deadline only bounds this one validation, never the final mission.
    def ready():
        return (time.monotonic()-start<180 and
                shutil.disk_usage(out).free>FLOOR+150_000_000+io.telemetry_bytes+len(driver.trace)*3000)
    try:
        controller=Controller(index,io,log,lambda s:print(s,flush=True),160,1)
        log['status']=controller.run(ready)
    except Hold as exc:
        log['status']='HOLD: '+str(exc)
    finally:
        log.update(trace=driver.trace,events=driver.events,stats=driver.stats,
                   s300_counts=io.counts,s300_native_rays=io.navigation_rays,
                   s300_ray_engine='mujoco_warp.rays',s300_ray_device='cuda:0',
                   duration_s=float(d.time),wall_s=time.monotonic()-start)
        save(out/'motion.json',log)
        if io.samples:
            np.savez(out/'s300.npz',points=np.concatenate(io.samples),lengths=list(map(len,io.samples)))
        fusion=io.device.close(merge=False)
        print('Validation status',log['status'],'simulated seconds',log['duration_s'],
              'wall seconds',log['wall_s'],'S300 GPU rays',sum(io.navigation_rays),
              'exposures',len(fusion['frames']),'registered rows',fusion['mobile_points'],flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('source','fixed','map','out'):
        p.add_argument(name,type=Path)
    args=p.parse_args()
    run(args.source,args.fixed,args.map,args.out)
