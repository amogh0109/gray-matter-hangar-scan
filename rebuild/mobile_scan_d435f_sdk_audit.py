"""CPU-only optical diagnostic on a plane. No controller, production hooks or scoring."""
import hashlib
import json
from pathlib import Path
import sys
import time

import mujoco
import numpy as np

from .mobile_scan_d435f_bench import PIX, ROI, bench_model
from .mobile_scan_sensor import Exposure, profile, NEAR, FAR
from .mobile_scan_d435f_v3 import VarianceExposure, settings, VERSION, WHITE

SEED=30491
SDK="50d06ec64d2c9b3d857ba0a1cb9cd04a38ef2160"
CENTRAL=np.zeros(PIX.shape,bool)
CENTRAL[ROI]=True


def read_stages(camera):
    """Read-only snapshot of mask counts at sensor return, before any cloud code."""
    counts={}
    code=camera.read.__func__.__code__
    def count(frame,event,value):
        if event!='return' or frame.f_code is not code or value is None:
            return
        a=frame.f_locals
        if code is Exposure.read.__code__:
            idx,mm=a['i'],a['z']
        else:
            idx,mm=a['good'],a['measured']
        central=CENTRAL.ravel()[idx]
        passed=central&(mm>=NEAR)&(mm<=FAR)
        observed=central&a['valid']
        counts.update(geometry_or_initial_range=int(CENTRAL.sum()-central.sum()),
                      noisy_range=int(central.sum()-passed.sum()),
                      random_loss=int(passed.sum()-observed.sum()),
                      nonzero=int(observed.sum()))
    old=sys.getprofile()
    if old is not None:
        raise RuntimeError('Refuse to displace another profiler')
    try:
        sys.setprofile(count)
        img=camera.read(PIX)
    finally:
        sys.setprofile(old)
    if sum(counts.values())!=CENTRAL.sum() or counts['nonzero']!=np.count_nonzero(img[ROI]):
        raise ValueError('Counts do not reconcile with raw Z16')
    return img,counts


def temporal(stack):
    """SDK readme metric and implementation FIFO variant. Requires at least one valid read per pixel."""
    ratio=[]
    for y in range(0,stack.shape[1],24):
        z=stack[:,y:y+24].astype(np.float64)
        ok=z>0
        if not ok.any(axis=0).all():
            raise ValueError('No samples in one or more pixels. Report missing coverage separately.')
        z[~ok]=np.nan
        ratio.append(np.nanstd(z,axis=0,ddof=0)/np.nanmedian(z,axis=0))
    return 100*float(np.median(np.vstack(ratio)))


def check(kind):
    model,data=bench_model(2.,0.)
    if kind=='production':
        cam=Exposure(model,data,SEED,sensor=profile('D435f'))
    elif kind in (VERSION,WHITE):
        cam=VarianceExposure(model,data,SEED,sensor=settings(white_bench=kind==WHITE))
    else:
        raise ValueError(kind)
    raw=np.empty((40,576,1024),np.uint16)
    stages=[]
    digest=hashlib.sha256()
    for t in range(40):
        img,counts=read_stages(cam)
        digest.update(img)
        raw[t]=img[ROI]
        stages.append(counts)
    # Replay the first uninstrumented exposure to guard against observer effects.
    other=type(cam)(model,data,SEED,sensor=cam.sensor)
    np.testing.assert_array_equal(other.read(PIX)[ROI],raw[0])
    rate=100*np.count_nonzero(raw,axis=(1,2))/CENTRAL.sum()
    return dict(kind=kind,loss_probability=cam.sensor['dropout'],frames=40,
                temporal_readme_40_pct=temporal(raw),temporal_source_fifo_39_pct=temporal(raw[1:]),
                min_nonzero_per_pixel=int((raw>0).sum(axis=0).min()),
                fill_pct=float(rate.mean()),min_fill_pct=float(rate.min()),
                below_99=int((rate<99.).sum()),native_sha256=digest.hexdigest(),
                stage_totals={k:sum(s[k] for s in stages) for k in stages[0]},
                first_roi_uninstrumented_matches=True,frames_counts=stages)


def main(out):
    if out.exists():
        raise FileExistsError(out)
    start=time.monotonic()
    result=dict(seed=SEED,z_m=2.,tilt_deg=0,ROI=[128,72,1152,648],sdk_reference=SDK,
                conditions="Stationary geometry only. Ambient NIR, emitter power and temperature unmeasured.",
                numpy=np.__version__,mujoco=mujoco.__version__,sources={},rows=[])
    for name in ('mobile_scan_sensor','mobile_scan_d435f_v3','mobile_scan_d435f_bench',
                 'mobile_scan_d435f_sdk_audit'):
        result['sources'][name]=hashlib.sha256(Path(__file__).with_name(name+'.py').read_bytes()).hexdigest()
    for kind in ('production',VERSION,WHITE):
        row=check(kind)
        result['rows'].append(row)
        print({k:v for k,v in row.items() if k!='frames_counts'},flush=True)
    result['elapsed_s']=round(time.monotonic()-start,3)
    with out.open('x') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    if json.loads(out.read_bytes())!=result:
        raise ValueError('Readback failed')
    print(result['elapsed_s'])


if __name__=='__main__':
    main(Path(sys.argv[1]))
