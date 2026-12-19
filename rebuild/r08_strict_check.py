"""Bounded official ray cross-check. No planning, scoring or survey outputs."""
import argparse
import os
from pathlib import Path
import time
import json
import numpy as np
import warp as wp

def timed(fn,*args):
    t=time.perf_counter()
    result=fn(*args)
    return result,time.perf_counter()-t


def compare(x,y):
    valid=(x>0)&(y>0)
    delta=np.abs(x[valid].astype(float)-y[valid])
    return dict(n=x.size,valid=int(valid.sum()),different_status=int(((x>0)!=(y>0)).sum()),
                median_p99_max_mm=(np.quantile(delta,[.5,.99,1])*1000).tolist(),
                beyond_1mm=int((delta>.001).sum()))


def check(source):
    from .r08_p40_strict import FixedScene,Station,MapFilter
    import mujoco as mj
    from . import native,p40_trial,scene_layout
    from .engine_scene import Rays
    os.environ['GRAYMATTER_LAYOUT']=p40_trial.R08_LAYOUT
    cfg,grid,meta=native.sensor_settings()
    layout=native.rig(scene_layout.stations(),42017)
    m=native.scene(source,layout,p40_trial.provider(scene_layout.name()))
    scene=FixedScene(m)
    reference=Rays(m)
    building=native.model_from_meshes({'hangar':native.stl_bytes(native.HANGAR)})
    f=MapFilter(building,*grid)
    results=[]
    from . import native_sensor as diagnostic
    for j in [0,7,14]:
        s=Station(scene,layout[j],cfg,42017)
        old=diagnostic.Station(m,layout[j],cfg,42017)
        columns=np.linspace(0,80554,9,dtype=int)
        gpu,mu,previous=[],[],[]
        secs=0.
        for k in columns:
            x=s.sample(int(k),1,raw=True)
            rays=scene.v.numpy().reshape(-1,3)
            y,t=timed(reference.trace,s.eye,rays,s.exclude)
            secs+=t
            gpu.append(x.ravel())
            mu.append(y)
            previous.append(old.sample(int(k),1,raw=True).ravel())
        a,b,c=map(np.concatenate,[gpu,mu,previous])
        report=dict(sid=layout[j][0],columns=columns.tolist(),cpu_s=secs,
                    mjwarp_vs_mj_multiRay=compare(a,b),diagnostic_vs_mj_multiRay=compare(c,b))
        report['noise_vs_diagnostic']=compare(s.sample(74000,2),old.sample(74000,2))
        # Throughput in disjoint native blocks. No actor or target coordinates used.
        s.sample(0,128)
        old.sample(0,128)
        report['gpu_seconds']=[]
        report['map_seconds']=[]
        report['diagnostic_seconds']=[]
        print('raw parity',report,flush=True)
        samples=s.navigation()
        pose=native.estimate(native.Observation(grid[0][8::16],grid[1][8::16],samples))
        report['estimated_plane_rms_mm']=1000*pose.rms_m
        f.select(pose,0,s.sample(0,128))
        for k in range(0,s.cols-128,10000):
            block,t=timed(s.sample,k,128)
            test=block[8::16,8::16].copy()
            test[test<=0]=np.nan
            np.testing.assert_array_equal(test,samples[k//16:k//16+len(test)])
            report['gpu_seconds'].append(t)
            _,t=timed(f.select,pose,k*s.rows,block)
            report['map_seconds'].append(t)
            _,t=timed(old.sample,k,128)
            report['diagnostic_seconds'].append(t)
        results.append(report)
        print(json.dumps(report),flush=True)
    return dict(mujoco=mj.__version__,warp=wp.__version__,rows=s.rows,columns=s.cols,
                block_columns=128,results=results)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('receipt',type=Path)
    args=p.parse_args()
    wp.config.kernel_cache_dir=os.environ['WARP_CACHE_PATH']
    wp.init()
    with args.receipt.open('x') as result:
        json.dump(check(args.source),result,indent=2,allow_nan=False)
