"""Isolated, fresh same-station P40 exposure via Release07 physics. No evaluator."""
from pathlib import Path
import sys
import os
import hashlib
import json
import time
import numpy as np


def sha(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()

def fit_repeat(out,sid):
    from coverage07_wall_fit import calibrate
    path=out/f'evidence/S{sid:02}.npz'
    with np.load(path) as z:
        model=calibrate(z,dict(xyz=z['origin'],rotation=z['rotation']))
    model['measurement_sha256']=sha(path)
    with (out/'fit.json').open('x') as f:
        json.dump(model,f,indent=2)


def expose(path,config,az,el,out,sid=1):
    from rebuild import native as n
    from rebuild.native_sensor import Station
    setup=n.rig(n.scene_layout.stations(),42017)
    assert len(setup)==16 and setup[0][0]==1
    scene=n.scene(path,setup,n.p40_trial.provider(n.scene_layout.name()))
    seating=n.p40_trial.inspect(scene,n.contacts(scene),n.scene_layout.name(),len(setup))
    (out/'physics-seating.json').write_text(json.dumps(seating,indent=2))
    if not seating['verified'] or seating['collisions']:
        raise RuntimeError('Fixture contacts')
    head=Station(scene,next(row for row in setup if row[0]==sid),config,42017,sequence=1)
    step=n.INDEX_STRIDE
    pick=slice(step//2,None,step)
    index=np.empty((len(az[pick]),len(el[pick])),dtype='<f4')
    count=valid=0
    with (out/f'.measured/S{sid:02}.ranges').open('xb') as f:
        for start,block in n.range_blocks(head,len(az)):
            n.guard(out,block.nbytes)
            count+=block.size
            valid+=int(np.count_nonzero(block>0))
            block[block<=0]=np.nan
            index[start//step:start//step+len(block[pick])]=block[pick,pick]
            block.tofile(f)
    assert count==len(az)*len(el)==2613687530
    return n.Observation(az[pick],el[pick],index),valid


def repeat(release,run,out,sid=1):
    start=time.monotonic()
    os.environ['GRAYMATTER_LAYOUT']='trial-p40-gst'
    sys.path.insert(0,str(release))
    manifest=sha(release/'files.json')
    assert manifest=='d339b6d8471b9e173d99aaf11de22739a61b9ced3239ef980d5598c0fb33ff47'
    for file,digest in json.loads((release/'files.json').read_text()).items():
        if sha(release/file)!=digest:
            raise ValueError(file)
    assert sha(run/'run.json')=='db0c80d70a52b018385806c74c4963e6c2de48a8f15216a768e34f955d9ad3f9'
    from rebuild import native as n
    from rebuild.native_stream import Collector,admission
    from research.industrial.p40_gst_checks import keep_measured
    import warp as wp
    wp.config.kernel_cache_dir=os.environ['TEMP']+'/repeat07-warp'
    cfg,(az,el),profile=n.sensor_settings()
    out.mkdir(parents=True,exist_ok=False)
    admission(out,len(az)*len(el),16)
    (out/'.measured').mkdir()
    (out/'evidence').mkdir()
    mesh=Path('public/models/b787_10.stl')
    tag=f'S{sid:02}'
    print('Full',tag,'repeat',profile['rays_per_station'],flush=True)
    data,valid=expose(mesh,cfg,az,el,out,sid)
    measured=time.monotonic()-start
    print('Measured',valid,'valid',measured,flush=True)
    pose=n.estimate(data)
    np.savez(out/f'evidence/{tag}.npz',origin=pose.origin,rotation=pose.rotation,azimuth=data.azimuth,
             elevation=data.elevation,ranges=data.ranges,index_stride=n.INDEX_STRIDE,
             full_azimuth=az,full_elevation=el)
    collector=Collector(out,(az,el),lambda t:print(t,flush=True),16,profile['fixture_exclusion_m'],supports=True)
    collector.reduce(sid,pose)
    # Use the other 15 survey estimates for the unchanged fixtures.
    others=[p for p in json.loads((run/'run.json').read_text())['stations'] if p['id']!=sid]
    assert len(others)==15
    margin=.005+3*max([pose.rms_m]+[p['planeRmsM'] for p in others])
    heads=np.array([pose.origin]+[p['xyz'] for p in others])
    tables=np.cos(az),np.sin(az),np.cos(el),np.sin(el)
    count=0
    xyz_hash=hashlib.sha256()
    final=out/f'evidence/{tag}.bin'
    candidate=out/f'.measured/{tag}.candidate'
    with candidate.open('rb') as f,final.open('xb') as g:
        while True:
            records=np.fromfile(f,dtype=n.EVIDENCE,count=250000)
            if not len(records):
                break
            xyz=n.project(tables,records['ray_index'],records['range_m'],pose)
            keep=keep_measured(xyz,heads,margin)
            records[keep].tofile(g)
            count+=int(keep.sum())
            xyz_hash.update(xyz[keep])
    info=dict(profile=profile,ray_count=len(az)*len(el),valid=valid,station=sid,sequence=1,seed=42017,
              source_manifest_sha256=manifest,source_mesh_sha256=sha(mesh),retained=count,
              candidate=collector.candidates,pose_rms_m=pose.rms_m,fixture_margin_m=margin,
              raw_sha256=sha(final),index_sha256=sha(out/f'evidence/{tag}.npz'),
              xyz_sha256=xyz_hash.hexdigest(),measure_s=measured,elapsed_s=time.monotonic()-start)
    # Scope to this call's brand-new directory. Never remove an existing experiment.
    if sid!=1:
        assert candidate.stat().st_size==8*collector.candidates
        candidate.unlink()
    fit_repeat(out,sid)
    record=out/'repeat.json.part'
    record.write_text(json.dumps(info,indent=2))
    record.rename(out/'repeat.json')
    print(count,info['elapsed_s'],flush=True)


if __name__=='__main__':
    if sys.platform=='win32':
        import ctypes
        state=ctypes.create_string_buffer(12)
        # On low battery let the host sleep between stations. No OS settings changes.
        while ctypes.windll.kernel32.GetSystemPowerStatus(state) and state.raw[0]==0 and state.raw[2]<=7:
            print('Waiting for laptop power before next exposure',flush=True)
            time.sleep(20)
    repeat(*map(Path,sys.argv[1:4]),sid=int(sys.argv[4]) if len(sys.argv)>4 else 1)
