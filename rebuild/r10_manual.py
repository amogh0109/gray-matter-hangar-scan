"""Windows operator entry points for the same R10 core used by browser uploads."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import os
import subprocess
import sys
from .r10_runner import PRIMARY,SECONDARY,fresh_admission,staged_manifest,preview_manifest
from .r10_power import profile,begin,remaining
from .r10_evidence import read

ROOT=Path(__file__).resolve().parents[1]
SCRATCH=Path(os.environ.get('GRAYMATTER_RUNTIME_DIR',ROOT/'.rebuild-runtime')).expanduser().absolute()


def interpreter(name):
    path=Path(os.environ.get(name,sys.executable)).expanduser().resolve()
    if not path.is_file():
        raise ValueError(f'{name} must name an installed Python interpreter: {path}')
    return path


GPU=interpreter('GRAYMATTER_GPU_PYTHON')
DESKTOP=interpreter('GRAYMATTER_DESKTOP_PYTHON')
AUDIT=interpreter('GRAYMATTER_AUDIT_PYTHON')


def environment(cuda,scratch=None):
    scratch=Path(scratch or SCRATCH).absolute()
    scratch.mkdir(parents=True,exist_ok=True)
    if scratch.resolve()!=scratch:
        raise ValueError('Aliased runtime directory')
    for name in ('temp','cuda','warp'):
        folder=scratch/name
        folder.mkdir(exist_ok=True)
        if not folder.is_dir() or folder.resolve()!=folder:
            raise ValueError('Aliased runtime subdirectory')
    env=os.environ.copy()
    env.update(TEMP=str(scratch/'temp'),TMP=str(scratch/'temp'),TMPDIR=str(scratch/'temp'),
               PYTHONDONTWRITEBYTECODE='1',PYGAME_HIDE_SUPPORT_PROMPT='1',PYTHONIOENCODING='utf8',
               OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',
               CUDA_CACHE_PATH=str(scratch/'cuda'),WARP_CACHE_PATH=str(scratch/'warp'),
               GRAYMATTER_GPU_PYTHON=str(GPU),GRAYMATTER_DESKTOP_PYTHON=str(DESKTOP),
               GRAYMATTER_AUDIT_PYTHON=str(AUDIT),GRAYMATTER_R10_MANUAL='1')
    env.pop('PYTHONPATH',None)
    env['CUDA_VISIBLE_DEVICES']='0' if cuda else '-1'
    return env


def call(python,args,env):
    subprocess.run([str(python),'-B','-u',*map(str,args)],cwd=ROOT,env=env,check=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',type=Path,default=ROOT/'public/models/b787_10.stl')
    parser.add_argument('--job',type=Path)
    parser.add_argument('--base',type=Path)
    parser.add_argument('--detail',type=Path,action='append',default=[])
    parser.add_argument('--windows',type=int,default=32,help='Maximum windows per adaptive batch; the fresh acquisition repeats batches within its measured/energy/storage limits')
    parser.add_argument('--surveys',type=int,choices=(1,2),default=2)
    parser.add_argument('--power-profile',type=Path)
    parser.add_argument('--check',action='store_true')
    parser.add_argument('--manifest-out',type=Path,help='Write a measured-only fixed manifest with --check --base, without starting the GPU')
    parser.add_argument('--web',action='store_true',help='Launch the loopback STL upload interface')
    parser.add_argument('--port',type=int,help='Loopback port (upload 5204, new replay 5205)')
    parser.add_argument('--replay',type=Path)
    parser.add_argument('--evaluate',action='store_true',help='Run independent offline assessment after export')
    a=parser.parse_args()
    if a.manifest_out and not (a.check and a.base and not a.web and not a.replay):
        parser.error('--manifest-out requires staged --check --base')
    if a.replay:
        if a.check:
            preview_manifest(read(a.replay/'fixed/run.json'))
            return
        subprocess.Popen([str(DESKTOP),'-B','-m','rebuild.r10_app',str(a.replay)],cwd=ROOT,env=environment(False))
        return call(DESKTOP,['-m','rebuild.r10_web',a.replay,'--port',a.port or 5205],environment(False))
    if not sys.stdin.isatty() and not a.check:
        raise RuntimeError('Complete R10 acquisition must be initiated by the operator')
    power=profile(a.power_profile)
    name='r10-'+datetime.now().strftime('%Y%m%d-%H%M%S')
    job=(a.job or ((SECONDARY if a.base else PRIMARY)/name)).resolve()
    if a.web and a.base:
        parser.error('Upload mode accepts a fresh STL, independent of staged evidence')
    if a.base:
        manifest=staged_manifest(a.base,a.detail,a.source)
        preview_manifest(manifest)
        if a.manifest_out:
            with a.manifest_out.open('x',encoding='utf8') as file:
                json.dump(manifest,file,indent=2,allow_nan=False)
            print('Measured-only manifest written:',a.manifest_out)
    else:
        fresh_admission(job,a.windows,a.surveys,power)
        from .r10_detail import COARSE_SECONDS,DETAIL_SECONDS
        left=remaining(begin(a.surveys,power),1)
        print('Station power profile',power['model'],'nominal remaining seconds',round(left,2))
        if power['configured']:
            print('External power profile is a sourced inactive estimate; assembly scene integration is unresolved.')
        elif left<COARSE_SECONDS+DETAIL_SECONDS:
            print('Two surveys leave insufficient peak-bound power for independent adaptive pose surveys.')
            print('Use --surveys 1 for an energy-bounded fresh engineering run.')
    if a.check:
        print('Read-only admission and manifest check complete; no GPU jobs.')
        return
    if not a.base and (power['configured'] or left<COARSE_SECONDS+DETAIL_SECONDS):
        raise ValueError('Fresh adaptive acquisition requires a qualified power schedule; see --check')
    if a.web:
        args=['-m','rebuild.r10_web','--allow-upload','--surveys',a.surveys,'--windows',a.windows,'--port',a.port or 5204]
        if a.power_profile: args+=['--power-profile',a.power_profile]
        return call(DESKTOP,args,environment(False))
    args=['-m','rebuild.r10_runner',a.source,job,'--surveys',str(a.surveys),'--detail-windows',str(a.windows)]
    if a.power_profile: args+=['--power-profile',a.power_profile]
    if a.base:
        args+=['--base',a.base]
        for detail in a.detail:
            args+=['--detail',detail]
    call(GPU,args,environment(True))
    out=job
    if a.evaluate:
        call(AUDIT,['-m','analysis.r10_audit',out,a.source],environment(False))
    call(DESKTOP,['-m','rebuild.r10_app',out,'--smoke'],environment(False))
    subprocess.Popen([str(DESKTOP),'-B','-m','rebuild.r10_app',str(out)],cwd=ROOT,env=environment(False))
    call(DESKTOP,['-m','rebuild.r10_web',out,'--port',a.port or 5205],environment(False))


if __name__=='__main__':
    main()
