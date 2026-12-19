"""Local operator entry for the saved two-pass R08 acquisition. No fixed rescan."""
import argparse
import ctypes
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from .r08_pixels import FRAME_BOUND,IMAGE_BYTES,CACHE_RESERVE,paired

ROOT=Path(__file__).resolve().parents[1]
JOB=Path('D:/GrayMatter-runs/mjwarp08')
OTHER=JOB.parent/'solution-lab-r08/first'
TEMP=Path('F:/GrayMatter-runs/solution-lab-r08')
GPU=TEMP.parent/'offline-audit/mjwarp/env/Scripts/python.exe'
DESKTOP=ROOT/'.venv-rebuild/Scripts/python.exe'
AUDIT=ROOT/'.venv-analysis/Scripts/python.exe'
INPUT=ROOT/'public/models/b787_10.stl'
SHA='a1fee1267fcf21ef9368511e0d176c0219c658898ae2a06c3c44a98497b0cb42'
FLOOR=8<<30
SPARE=750_000_000
STAMP=datetime.now().strftime('%Y%m%d-%H%M%S-%f')
PORT=5199


def require(test,why):
    if not test:
        raise ValueError(why)


def environment(strict=False,cuda=False):
    env=os.environ.copy()
    env.pop('PYTHONPATH',None)
    env.update(TMP=str(TEMP),TEMP=str(TEMP),CUDA_CACHE_PATH=str(TEMP/'cuda'),
               WARP_CACHE_PATH=str(TEMP/'strict-warp'),PYTHONDONTWRITEBYTECODE='1',
               PYGAME_HIDE_SUPPORT_PROMPT='1',PYTHONIOENCODING='utf-8',OPENBLAS_NUM_THREADS='1',
               OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',GRAYMATTER_OFFLINE_CACHE=str(TEMP/'dual'))
    if strict:
        env['PYTHONPATH']=os.pathsep.join(map(str,[TEMP.parent/'solution-lab-portable/shared-ipc',TEMP/'strict-libs']))
    if not cuda:
        env['CUDA_VISIBLE_DEVICES']='-1'
    return env


def writer_reserve():
    # File occupancy only. Never pass this job's measurements or plans to the rover.
    if (TEMP/'cpu-diagnostic-stopped-20261218.json').is_file():
        return 0
    if not OTHER.exists() or (OTHER/'mission-result.json').is_file():
        return 0
    done=len(list((OTHER/'combined/mr130').glob('?????.json')))
    return 75_000_000+max(0,6-done)*100_271_000


def pending():
    for name in ('drive-request.json','mission-result.json','mission.npz','mission.json','clearance.npz'):
        require(not (JOB/name).exists(),f'{name} exists. Never overwrite a prior trial. Use --verify for a completed run.')
    require({p.name for p in (JOB/'combined').iterdir()}=={'run.json'},'Unexpected combined outputs. Inspect existing work.')
    require(not paired(JOB/'combined').exists(),'Secondary wrist output already exists. Inspect existing work.')


def view_ceiling(free,extra,secondary):
    # Observed map files total 18,754,419 bytes. Budget 20 MB here.
    primary=max(0,free-FLOOR-extra-75_000_000-20_000_000)
    ids=max(0,secondary-FLOOR-CACHE_RESERVE)
    return min(primary,ids)//FRAME_BOUND,primary//IMAGE_BYTES


def resources(extra):
    status=(ctypes.c_uint64*8)()
    status[0]=64
    require(ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(status)),'Memory counters unavailable')
    print('Free RAM and commit in bytes:',status[2],status[4])
    require(status[2]>1_500_000_000 and status[4]>1_900_000*1024,
            'Insufficient memory headroom. Close competing workloads and check again.')
    for loc,n in ((JOB,FLOOR+SPARE+extra),(TEMP,FLOOR+CACHE_RESERVE+FRAME_BOUND)):
        free=shutil.disk_usage(loc).free
        print(f'{loc.drive} available {free:,} bytes, required {n:,}, margin {free-n:,}')
        require(free>=n,f'Capacity hold on {loc.drive}. Preserve all prior measurements and free unrelated capacity.')
    free=shutil.disk_usage(JOB).free
    full,upper=view_ceiling(free,extra,shutil.disk_usage(TEMP).free)
    print(f'Current storage ceiling: {full} fully retained views or at most {upper} depth-only attempts.')
    print('Depth on D, accepted IDs on F. Sweeps, traces and other writes reduce this estimate.')
    return dict(primary_free=free,secondary_free=shutil.disk_usage(TEMP).free,
                other_writer_bytes=extra,full_frames_before_overheads=full,
                upper_attempts_before_overheads=upper,ram=status[2],commit=status[4])


def inspect_cpu():
    """Inspect sealed inputs and required modules without starting a simulator."""
    require(os.environ.get('CUDA_VISIBLE_DEVICES')=='-1','CPU preflight requires CUDA disabled')
    from importlib.metadata import version
    from .r08_strict_mission import validate_fixed
    from .r08_hardware import validate
    from .r08_wrist_mjwarp import Exposure
    from .r08_sensor import MR130
    import ipctk,igl,plyfile
    pinned={'mujoco-core':'4.2.0','mujoco-warp':'4.2.0','warp-lang':'1.20.1+cu12',
            'ipctk':'1.6.2','plyfile':'1.1.5'}
    for name,v in pinned.items():
        require(version(name)==v,'Check library version '+name)
    run=validate_fixed(INPUT,JOB)
    require(hashlib.sha256((JOB/'combined/run.json').read_bytes()).hexdigest()==SHA,'Wrong fixed receipt')
    proof=validate(run['installed_ids'])
    require(proof['simulation_eligible'] and not proof['actuation_authorized'],'Simulation inventory mismatch')
    print('Static preflight passed',pinned,run['points'],'fixed rows. Physical dispatch disabled.')


def run(log,python,args,env):
    cmd=[str(python),'-B','-u',*map(str,args)]
    with subprocess.Popen(cmd,env=env,cwd=ROOT,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                          text=True,encoding='utf-8',errors='replace') as stage:
        for line in stage.stdout:
            print(line,end='',flush=True)
            log.write(line)
        if stage.wait():
            raise RuntimeError(f'{args[1]} stopped. Review {log.name}')


def verify(log):
    # The isolated scorer is invoked only after the motion and stream are sealed.
    require((JOB/'mission-result.json').is_file(),'No sealed motion result. No launch attempted.')
    run(log,GPU,['-m','rebuild.r08_verify',JOB],environment(strict=True))
    run(log,AUDIT,['-m','analysis.r08_strict_audit',JOB,TEMP/'strict-audit','--measure','--mobile'],environment())
    report=json.loads((JOB/'mission-result.json').read_bytes())
    print('Whole-object assessment above. Elapsed simulated acquisition and rover time:',
          report['modeled_acquisition_and_drive_s'],'seconds. Physical dispatch disabled.')
    run(log,DESKTOP,['-m','rebuild.r08_app',JOB,'--smoke'],environment())


def replay():
    require((JOB/'mission-result.json').is_file(),'No sealed result for replay.')
    print('Opening Pygame. E selects the next exposure. Esc exits the desktop replay.')
    subprocess.Popen([str(DESKTOP),'-B','-m','rebuild.r08_app',str(JOB)],cwd=ROOT,env=environment())
    print('Keep this window open for browser replay. Ctrl+C stops the local viewer.')
    print('Use a separate drive with enough space if saving the full PLY.')
    subprocess.run([str(DESKTOP),'-B','-u','-m','rebuild.r08_web',str(JOB),'--port',str(PORT)],
                   cwd=ROOT,env=environment(),check=True)


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    mode=cli.add_mutually_exclusive_group()
    for arg in ('check','launch','verify','replay','inspect-cpu'):
        mode.add_argument('--'+arg,action='store_true')
    a=cli.parse_args()
    if a.inspect_cpu:
        return inspect_cpu()
    if a.replay:
        return replay()
    require(TEMP.is_dir() and JOB.is_dir(),'Mount the saved D: and F: volumes first.')
    for path in (GPU,AUDIT,DESKTOP,INPUT):
        require(path.is_file(),f'Missing required file {path}')
    path=TEMP/f'manual-{STAMP}.log'
    print('Release 08 | Simulation only | Log',path,flush=True)
    with path.open('x',encoding='utf8',buffering=1) as log:
        if a.verify:
            return verify(log)
        pending()
        extra=writer_reserve()
        print('Additional concurrent writer allowance:',extra)
        available=resources(extra)
        print('Fixed window 6,492 s. Rover ceiling 36,708 s. Loaded runtime and charging unverified.')
        config=dict(mode='interactive' if a.launch else 'check',created=datetime.now().astimezone().isoformat(),
                    fixed_receipt_sha256=SHA,backend='mujoco_warp.rays',device='cuda:0',
                    navigation_backend='mujoco_warp.rays',ray_policy='cuda-only',
                    stage='fixed-ready',reserve_each=FLOOR,capacity=available,storage='mr130-indexed-v1',
                    log=path.name,port=PORT,physical_dispatch=False,
                    commands=['r08_strict_mission --fixed-ready','r08_verify',
                              'analysis.r08_strict_audit --measure --mobile','r08_app','r08_web'])
        with path.with_suffix('.json').open('x',encoding='utf8') as f:
            json.dump(config,f,indent=2)
        run(log,GPU,['-m','rebuild.r08_manual','--inspect-cpu'],environment(strict=True))
        run(log,AUDIT,['-c','from analysis import r08_strict_audit'],environment())
        run(log,DESKTOP,['-c','from rebuild import r08_app,r08_web'],environment())
        if not a.launch:
            print('DRY RUN complete. Static evidence and dependencies checked.')
            return
        require(sys.stdin.isatty(),'Manual start only. Use the Windows launcher interactively.')
        # Exclusivity through a kernel handle. Released on normal exit or process loss.
        kernel=ctypes.WinDLL('kernel32',use_last_error=True)
        kernel.CreateMutexW.restype=ctypes.c_void_p
        lock=kernel.CreateMutexW(None,False,'Local\\GrayMatter-R08-mjwarp08')
        require(lock and ctypes.get_last_error()!=183,'Another interactive launch is already running.')
        pending()
        resources(extra)
        print('Starting CUDA device preflight, measured map, then GPU sensor acquisition and guarded rover.')
        gpu=environment(strict=True,cuda=True)
        gpu['GRAYMATTER_R08_WRITER_BYTES']=str(extra)
        gpu['GRAYMATTER_R08_PIXEL_STORAGE']='paired'
        run(log,GPU,['-m','rebuild.r08_strict_mission',INPUT,JOB,'--fixed-ready'],gpu)
        verify(log)
    replay()


if __name__=='__main__':
    try:
        main()
    except Exception as exc:
        print('STOP:',exc,file=sys.stderr)
        sys.exit(1)
