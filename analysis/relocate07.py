"""Isolated fixed-only comparison. Same Release 07 sensor, scene and registration code.
Run with python -B analysis/relocate07.py RELEASE_DIR NEW_STUDY_DIR INPUT_STL [--acquire].
No scoring or reference inputs. The STL argument goes to the physics scene only.
"""
import argparse
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import time

LAYOUT = 'trial-p40-gst-middle24'
SEED = 42017
# 'side pair to middle ends' in research/industrial/view_options_20261217.py.
SITES = {2:[39.25,0,7.65],4:[-39.25,0,7.65]}


def sha(file):
    with file.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def write(path,obj):
    with path.open('x',encoding='utf8') as f:
        json.dump(obj,f,indent=2,allow_nan=False)


def check(ok,reason):
    if not ok:
        raise ValueError(reason)


def experiment(release,out,mesh,acquire):
    for key in ['GRAYMATTER_PRIMARY_ROOT','GRAYMATTER_MERGED_ROOT','GRAYMATTER_MERGED_MODE']:
        check(key not in os.environ,'Use dedicated non-service output')
    os.environ['GRAYMATTER_LAYOUT']=LAYOUT
    os.environ['GRAYMATTER_CUDA_BUFFERS']='2'
    sys.path.insert(0,str(release))
    src=release/'files.json'
    check(sha(src)=='d339b6d8471b9e173d99aaf11de22739a61b9ced3239ef980d5598c0fb33ff47',
          'Release identity mismatch')
    for name,digest in json.loads(src.read_bytes()).items():
        check(sha(release/name)==digest,name)
    from rebuild import native as n
    from rebuild import native_stream as stream
    check(Path(n.__file__).resolve().is_relative_to(release),'Unsealed import')
    layout=n.scene_layout.ROOT/'trial-p40-gst.json'
    config=json.loads(layout.read_bytes())
    config.update(id=LAYOUT,scope='Experimental fixed relocation only. No deployment.')
    multi=json.loads((layout.parent/'trial-p40-gst-multi.json').read_bytes())
    config['tripods']=multi['tripods']
    config['support_reference']=multi['support_reference']
    for s in config['stations']:
        if s['id'] in SITES:
            s['xyz']=SITES[s['id']]
    for group in config['tripods']:
        group['station_ids']=[s['id'] for s in config['stations']
                              if abs(s['xyz'][2]-1.65-group['deck_z_m'])<1e-7]
        group['qty']=len(group['station_ids'])
    out.mkdir(parents=True,exist_ok=False)
    trial=out/(LAYOUT+'.json')
    write(trial,config)
    # Add one process-local layout identifier to the exact GST provider,
    # keeping all original support, count, safety and storage checks.
    n.p40_trial.SUPPORTED=(*n.p40_trial.SUPPORTED,LAYOUT)
    n.scene_layout.ROOT=out
    heads=n.scene_layout.stations()
    check(len(heads)==16 and all(not s['inverted'] for s in heads),'Station inventory')
    cfg,grid,acq=n.sensor_settings()
    rays=len(grid[0])*len(grid[1])
    check(rays==2613687530 and acq['support_check']=='physics-seating.json','Native P40 GST')
    free=shutil.disk_usage(out).free
    cap=stream.disk_limit(free-n.concurrent_reserve(),rays,len(heads))
    stream.admission(out,rays,len(heads))
    info=dict(start=dt.datetime.now().astimezone().isoformat(),source_manifest_sha256=sha(src),
              source_layout_sha256=sha(layout),layout=LAYOUT,trial_layout_sha256=sha(trial),
              launcher_sha256=sha(Path(__file__)),native_seed=SEED,sequence=0,acquire=acquire,
              total_rays=rays*len(heads),minimum_bytes=stream.required_bytes(rays,len(heads))+
              n.MIN_FREE+n.concurrent_reserve(),free_bytes=free,reserved_bytes=n.concurrent_reserve(),
              candidate_capacity=cap)
    print(info,flush=True)
    write(out/'study.json',info)
    if not acquire:
        model=n.scene(mesh,n.rig(heads,SEED),n.p40_trial.provider(LAYOUT))
        seats=n.p40_trial.inspect(model,n.contacts(model),LAYOUT,len(heads))
        write(out/'physics-seating.json',seats)
        print('Seats',len(seats['planned_seating']),'collisions',len(seats['collisions']),flush=True)
        check(seats['verified'] and not seats['collisions'],'Fixture contact')
        return
    import warp as wp
    wp.config.kernel_cache_dir=str(Path(os.environ['TEMP'])/'warp-middle24')
    start=time.monotonic()
    def report(message):
        text=f'{time.monotonic()-start:.2f}s {message}'
        with (out/'progress.log').open('a',encoding='utf8') as f:
            f.write(text+'\n')
        print(text,flush=True)
    r=n.run_native(mesh,out,report,SEED)
    check(r['layout']==LAYOUT and r['acquisition']['verified_seats']==48 and
          r['installed_ids']==config['station_ids'] and not r['collisions'],'Run metadata')
    check(sum(s['points'] for s in r['stations'])==r['points'],'Retained rows')
    paths=sorted(p for p in out.rglob('*') if p.is_file() and p.name!='progress.log')
    write(out/'sealed.json',dict(elapsed_s=time.monotonic()-start,points=r['points'],
        source_stl_sha256=sha(mesh),sha256={p.relative_to(out).as_posix():sha(p) for p in paths}))
    report('Sealed fixed stage')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for arg in ('release','out','mesh'):
        parser.add_argument(arg,type=Path)
    parser.add_argument('--acquire',action='store_true')
    a=parser.parse_args()
    experiment(a.release.resolve(),a.out.resolve(),a.mesh.resolve(),a.acquire)
