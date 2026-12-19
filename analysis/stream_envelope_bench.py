"""Offline planar optical qualification. No run data or aircraft."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import time
import numpy as np
import mujoco as mj

from .stream_d435f_calibration import bounds,raw_stats,SDK
from rebuild.mobile_rig import BASE,CAMERA,RADIUS
from rebuild.mobile_scan_sensor import Exposure,from_report,FX,FY,pixels
from rebuild.mobile_scan_envelope import VERSION

CASES=((.4,0),(1.,0),(2.,0),(1.,25),(1.5,-15))
SEEDS=(1138,74291)
REPORT=dict(mobile_profile='rbkairos-safety-d435f',depth_noise_profile=VERSION)
PIX=pixels(1)
X0,X1=bounds(1280)
Y0,Y1=bounds(720)
Y,X=np.mgrid[Y0:Y1,X0:X1]
X=(639.5-X)/FX
Y=(359.5-Y)/FY
DESIGN=np.stack((np.ones_like(X),X,Y),axis=2)


def plane(z,tilt,seed):
    x,y,h=CAMERA
    t=np.deg2rad(tilt)
    m=mj.MjModel.from_xml_string(f"""<mujoco><worldbody>
    <body name="{BASE}" pos="0 0 {RADIUS}"/>
    <geom type="box" size=".01 7 7" euler="0 0 {tilt}"
        pos="{x+z+.01*np.cos(t)} {y+.01*np.sin(t)} {h}" rgba="1 1 1 1"/>
    </worldbody></mujoco>""")
    d=mj.MjData(m)
    mj.mj_forward(m,d)
    return Exposure(m,d,seed,sensor=from_report(REPORT))


def measure(z,tilt,seed,n=40):
    cam=plane(z,tilt,seed)
    ideal=z/(1+X*np.tan(np.deg2rad(tilt)))
    raw=np.empty((n,Y1-Y0,X1-X0),dtype='<u2')
    stats=[]
    digest=hashlib.sha256()
    for i in range(n):
        a=cam.full()
        digest.update(a)
        if a.shape!=(720,1280) or a.dtype!=np.uint16 or sum(cam.losses.values())+np.count_nonzero(a)!=a.size:
            raise ValueError('Exposure ledger mismatch')
        raw[i]=a[Y0:Y1,X0:X1]
        good=raw[i]>0
        observed=raw[i][good]*.001
        p=DESIGN[good]
        fit=np.linalg.solve(p.T@p,p.T@(1/observed))
        stats.append([float(np.std(observed*(p@fit)-1.)*100),
                      float(np.median(observed/ideal[good]-1.)*100)])
    spatial,bias=np.asarray(stats).T
    readings=raw_stats(raw)
    fifo=raw[1:]
    ratio=[]
    for y in range(0,fifo.shape[1],16):
        block=fifo[:,y:y+16].astype(float)
        block[block==0]=np.nan
        # SDK leaves the division matrix at zero for sites with no depth.
        # These remain missing in fill and never_observed.
        present=np.isfinite(block).any(axis=0)
        row=np.zeros(present.shape)
        if present.any():
            samples=block[:,present]
            row[present]=np.nanstd(samples,axis=0)/np.nanmedian(samples,axis=0)
        ratio.append(row)
    fifo_noise=float(100*np.median(np.vstack(ratio)))
    return dict(seed=seed,center_m=z,angle_deg=tilt,frames=n,backend=cam.backend,sha256=digest.hexdigest(),
        **readings,temporal_source_fifo_pct=fifo_noise,spatial_pct=float(spatial.mean()),
        max_spatial_pct=float(spatial.max()),bias_pct=float(bias.mean()),max_abs_bias_pct=float(abs(bias).max()),
        comparisons=dict(fill=readings['below_99']==0,temporal=max(fifo_noise,readings['temporal_readme_pct'])<=1,
                         spatial=bool(spatial.max()<=2),bias=bool(abs(bias).max()<=2)))


def main(dest):
    if dest.exists():
        raise FileExistsError(dest)
    os.environ['GMR_D435_CPU']='1'
    root=Path(__file__).resolve().parent.parent
    def sources():
        return {p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in
                [Path(__file__),Path(__file__).with_name('stream_d435f_calibration.py'),
                 root/'rebuild/mobile_scan_sensor.py',root/'rebuild/mobile_scan_envelope.py']}
    start=time.monotonic()
    info=dict(sdk=SDK,roi=[X0,Y0,X1,Y1],engine=mj.__version__,numpy=np.__version__,
              config=from_report(REPORT),sources=sources(),rows=[],held_out=SEEDS[1],
              limitations='Geometric proxy only. No photometry, material or thermal calibration.')
    for seed in SEEDS:
        for z,tilt in CASES:
            r=measure(z,tilt,seed)
            print(seed,z,tilt,round(time.monotonic()-start,1),r,flush=True)
            info['rows'].append(r)
    if sources()!=info['sources']:
        raise ValueError('Camera sources changed during bench')
    info['elapsed_s']=round(time.monotonic()-start,3)
    text=json.dumps(info,allow_nan=False,indent=2)
    with dest.open('x') as f:
        f.write(text)
    if json.loads(dest.read_bytes())!=info:
        raise ValueError('Readback failed')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    main(parser.parse_args().out)
