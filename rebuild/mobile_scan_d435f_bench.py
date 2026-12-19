"""Bounded stationary optical bench. No flight/object mesh, grading or user run."""
import argparse
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import time

import mujoco as mj
import numpy as np

from .mobile_rig import BASE,CAMERA,RADIUS
from .mobile_scan_sensor import Exposure,profile,pixels,FX,FY,W,H
from .mobile_scan_d435f_v3 import settings,VarianceExposure,VERSION,WHITE

ROI=np.s_[72:648,128:1152]
PIX=pixels(1)
Y,X=np.indices((576,1024))
Y=(Y-287.5)/FY
X=(511.5-X)/FX
DESIGN=np.stack([np.ones_like(X),X,Y],axis=2)
SEEDS=(1138,98861)
# z is depth at the center ray. Both angles keep the interior ROI in range.
CASES=((.40,0),(.75,0),(1.,0),(1.5,0),(2.,0),(1.,25),(1.,-25),(1.5,15),(1.5,-15))
STRESS=((.30,0),(2.5,0),(1.5,30))


def bench_model(z,angle):
    x,y,h=CAMERA
    theta=math.radians(angle)
    # The front plane goes through the nominal central ray at depth z.
    center=(x+z+.01*math.cos(theta),y+.01*math.sin(theta),h)
    model=mj.MjModel.from_xml_string(f"""<mujoco><worldbody>
      <body name="{BASE}" pos="0 0 {RADIUS}"/>
      <geom type="box" size=".01 7 7" euler="0 0 {angle}"
          pos="{center[0]} {center[1]} {center[2]}" rgba="1 1 1 1"/>
      </worldbody></mujoco>""")
    data=mj.MjData(model)
    mj.mj_forward(model,data)
    return model,data


def measure(mode,z,angle,seed,n=10):
    if mode not in ('release03',WHITE,VERSION):
        raise ValueError('Unknown optical model')
    m,d=bench_model(z,angle)
    if mode=='release03':
        camera=Exposure(m,d,seed,sensor=profile('D435f'))
    else:
        camera=VarianceExposure(m,d,seed,sensor=settings(white_bench=mode==WHITE))
    expected=z/(1.+X*np.tan(np.deg2rad(angle)))
    # Calibration target is fixed. Keep mount error and optical perturbations.
    acc=np.zeros_like(X)
    squares=np.zeros_like(X)
    count=np.zeros_like(X)
    spatial=[]
    bias=[]
    fill=[]
    rejected=[]
    digest=hashlib.sha256()
    for _ in range(n):
        # Use the native full pixel grid and CPU MuJoCo backend on every exposure.
        image=camera.read(PIX)
        if image.shape!=(H,W) or image.dtype!=np.uint16:
            raise AssertionError('Depth format changed')
        digest.update(image)
        rejected.append(camera.projector_excluded)
        depth=image[ROI]*.001
        ok=depth>0
        fill.append(100.*ok.mean())
        if ok.sum()<1000:
            raise ValueError('Insufficient plane observations')
        count+=ok
        acc+=depth
        squares+=depth**2
        # Plane in calibrated pinhole coordinates. 1/z is affine in the
        # normalized pixel coordinates, even with an oblique target.
        p=DESIGN[ok]
        observed=depth[ok]
        inverse=1./observed
        co=np.linalg.solve(p.T@p,p.T@inverse)
        predicted=1./(p@co)
        spatial.append(np.std((observed-predicted)/predicted)*100)
        bias.append(np.mean(observed/expected[ok]-1.)*100)
    good=count>=2
    variance=(squares[good]-acc[good]**2/count[good])/(count[good]-1)
    relative=np.sqrt(np.maximum(variance,0.))/expected[good]*100
    metrics=dict(spatial_pct=float(np.mean(spatial)),temporal_pct=float(np.sqrt(np.mean(relative**2))),
                 temporal_mean_pixel_sd_pct=float(relative.mean()),bias_pct=float(np.mean(bias)),
                 fill_pct=float(np.mean(fill)),min_frame_fill_pct=float(np.min(fill)),
                 max_abs_frame_bias_pct=float(np.max(np.abs(bias))),
                 max_frame_spatial_pct=float(np.max(spatial)))
    criteria=dict(spatial=metrics['spatial_pct']<=2,temporal=metrics['temporal_pct']<=1,
                  bias=abs(metrics['bias_pct'])<=2,fill=metrics['fill_pct']>=99)
    return dict(mode=mode,z_m=z,incidence_deg=angle,seed=seed,frames=n,metrics=metrics,
                roi_depth_range_m=[float(expected.min()),float(expected.max())],
                native_sha256=digest.hexdigest(),projector_exclusions=sum(rejected),
                numerical_comparisons=criteria,temporal_pixels=int(good.sum()))


def main(file):
    if file.exists():
        raise FileExistsError(file)
    started=time.monotonic()
    jobs=[(WHITE,z,a,s) for s in SEEDS for z,a in CASES]
    jobs+=[(VERSION,z,a,SEEDS[0]) for z,a in (*STRESS,(1.,0),(2.,0))]
    jobs+=[('release03',z,0,SEEDS[0]) for z in (.4,1.,2.)]
    rows=[]
    for args in jobs:
        r=measure(*args)
        rows.append(r)
        print(args,[round(r['metrics'][k],5) for k in ('spatial_pct','temporal_pct','bias_pct','fill_pct')],
              'seconds',round(time.monotonic()-started,1),flush=True)
    info=dict(time=datetime.now().astimezone().isoformat(),release_sensor_sha256=hashlib.sha256(
        Path(__file__).with_name('mobile_scan_sensor.py').read_bytes()).hexdigest(),
        candidate_sha256=hashlib.sha256(Path(__file__).with_name('mobile_scan_d435f_v3.py').read_bytes()).hexdigest(),
        engine=mj.__version__,numpy=np.__version__,factory_proxy=settings(white_bench=True),
        engineering=settings(),rows=rows,elapsed_s=round(time.monotonic()-started,2),
        caution='Stationary geometric calibration proxy. No material, laser irradiance or auto exposure model. '
                'HD format, native samples and central 80 percent axes. No field certification.')
    with file.open('x',encoding='utf8') as f:
        json.dump(info,f,allow_nan=False,indent=2)
    if json.loads(file.read_text())!=info:
        raise ValueError('Receipt did not round-trip')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    main(parser.parse_args().out)
