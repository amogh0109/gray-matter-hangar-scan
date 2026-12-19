"""Interactive operator launch for the complete R09 strip mission."""
import argparse
from datetime import datetime
from pathlib import Path
import os
import shutil
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
SCRATCH=Path('F:/GrayMatter-runs/solution-lab-r08')
GPU=Path('F:/GrayMatter-runs/offline-audit/mjwarp/env/Scripts/python.exe')
DESKTOP=ROOT/'.venv-rebuild/Scripts/python.exe'
AUDIT=ROOT/'.venv-analysis/Scripts/python.exe'
FIXED=Path('D:/GrayMatter-runs/mjwarp08')
PREPARED=Path('F:/GrayMatter-runs/solution-lab-r09-deficiency')
FLOOR=8<<30


def environment(cuda=False):
    env=os.environ.copy()
    env.update(TEMP=str(SCRATCH),TMP=str(SCRATCH),PYTHONDONTWRITEBYTECODE='1',
               PYGAME_HIDE_SUPPORT_PROMPT='1',PYTHONIOENCODING='utf-8',OPENBLAS_NUM_THREADS='1',
               OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',CUDA_CACHE_PATH=str(SCRATCH/'cuda'),
               WARP_CACHE_PATH=str(SCRATCH/'strict-warp'),GRAYMATTER_R09_MANUAL='1')
    env.pop('PYTHONPATH',None)
    if cuda:
        env['PYTHONPATH']=os.pathsep.join(map(str,[SCRATCH.parent/'solution-lab-portable/shared-ipc',SCRATCH/'strict-libs']))
    else:
        env['CUDA_VISIBLE_DEVICES']='-1'
    return env


def call(python,args,env):
    subprocess.run([str(python),'-B','-u',*map(str,args)],cwd=ROOT,env=env,check=True)


def check(out):
    if not out.parent.is_dir() or out.exists() or out.drive.upper()!='F:':
        raise ValueError('Select a fresh F output directory')
    for p in (GPU,DESKTOP,AUDIT):
        if not p.is_file():
            raise ValueError(f'Missing environment {p}')
    if not (PREPARED/'preparation.json').is_file() or not (PREPARED/'mission.npz').is_file():
        raise ValueError('Missing measured deficiency ranking')
    for path in (FIXED,out.parent):
        free=shutil.disk_usage(path).free
        print(path.drive, 'free bytes',free,'headroom',free-FLOOR)
        if free<FLOOR+(150_000_000 if path==out.parent else 0):
            raise ValueError('Insufficient storage reserve')
    remaining=shutil.disk_usage(out.parent).free-FLOOR-75_000_000
    print('Uncompressed worst-case full-frame count before safety logs:',max(0,remaining//41_000_000))
    print('Compressed count depends on measured images. Drive and safety telemetry reduce capacity.')
    print('Fixed 6492 s. Catalogue rover allowance 36708 s. Loaded power and charging unverified.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--check',action='store_true')
    p.add_argument('--out',type=Path)
    a=p.parse_args()
    out=(a.out or Path('F:/GrayMatter-runs/r09-final-'+datetime.now().strftime('%Y%m%d-%H%M%S'))).resolve()
    check(out)
    if a.check:
        print('Static admission only. No CUDA work.')
        return
    if not sys.stdin.isatty():
        raise RuntimeError('Launch in Windows PowerShell or File Explorer')
    print('Output',out,flush=True)
    call(GPU,['-m','rebuild.r09_runner',ROOT/'public/models/b787_10.stl',out,'--prepared',PREPARED],environment(cuda=True))
    call(AUDIT,['-m','analysis.r09_audit',FIXED,SCRATCH/'strict-audit',out],environment())
    # Complete logical export hashing is a host computation after acquisition.
    call(DESKTOP,['-c',
         'from pathlib import Path;import sys;from rebuild.r09_export import seal;print(seal(Path(sys.argv[1]),Path(sys.argv[2])))',
         FIXED,out],environment())
    call(DESKTOP,['-m','rebuild.r09_app',out,'--smoke'],environment())
    subprocess.Popen([str(DESKTOP),'-B','-m','rebuild.r09_app',str(out)],cwd=ROOT,env=environment())
    call(DESKTOP,['-m','rebuild.r09_web',out,'--port','5201'],environment())


if __name__=='__main__':
    main()
