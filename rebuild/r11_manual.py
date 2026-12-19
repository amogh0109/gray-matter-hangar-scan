"""Operator-controlled launcher for the powered R11 engineering configuration."""
import os
import subprocess
import sys
from pathlib import Path
import time

from .r10_manual import ROOT,GPU,DESKTOP,environment


def main():
    args=sys.argv[1:]
    web='--web' in args
    if web:args.remove('--web')
    evaluate='--evaluate' in args
    if evaluate:args.remove('--evaluate')
    if web and not any(a=='--windows' or a.startswith('--windows=') for a in args):args.extend(['--windows','4'])
    if '--check' in args or '--help' in args or '-h' in args:
        from .r11_runner import main as check
        return check(args)
    if not sys.stdin.isatty():
        raise RuntimeError('The operator must explicitly launch the full R11 acquisition from a terminal')
    if web:
        if any(a=='--source' or a=='--job' or a.startswith(('--source=','--job=')) for a in args):
            raise ValueError('The upload service uses a fresh uploaded STL and exclusive server-assigned job directory')
        from .r11_runner import main as check
        if not check(args,preflight_only=True):
            raise RuntimeError('R11 web admission held; no GPU worker or service was launched')
        return subprocess.run([str(DESKTOP),'-B','-m','rebuild.r10_web','--allow-upload','--r11','--port','5207',*args,
                               *(['--evaluate'] if evaluate else [])],
            cwd=ROOT,env=environment(False),check=True)
    if '--job' not in args and not any(arg.startswith('--job=') for arg in args):
        def value(flag):
            return args[args.index(flag)+1] if flag in args else next((x.split('=',1)[1] for x in args if x.startswith(flag+'=')),None)
        from .r11_storage import configuration
        roots=[Path(args[i+1]) for i,x in enumerate(args) if x=='--storage-root']
        roots.extend(Path(x.split('=',1)[1]) for x in args if x.startswith('--storage-root='))
        primary,_,_=configuration(roots,value('--primary-root'),value('--output-volume'),'--external-only' in args)
        args=[*args,'--job',str(primary/('r11-'+time.strftime('%Y%m%d-%H%M%S')))]
    job=Path(args[args.index('--job')+1]) if '--job' in args else Path(next(a.split('=',1)[1] for a in args if a.startswith('--job=')))
    from .r11_runner import main as check
    if not check(args,preflight_only=True):
        raise RuntimeError('R11 preflight held. No GPU worker was launched.')
    from .r11_storage import runtime_environment
    env=runtime_environment(job.parent,True)
    env['GRAYMATTER_R11_MANUAL']='1'
    subprocess.run([str(GPU),'-B','-u','-m','rebuild.r11_runner',*args],cwd=ROOT,env=env,check=True)
    if not (job/'summary.json').is_file():
        raise RuntimeError('Powered worker exited without a sealed cloud')
    desktop=runtime_environment(job.parent,False)
    if evaluate:
        source=(Path(args[args.index('--source')+1]) if '--source' in args else
                Path(next((a.split('=',1)[1] for a in args if a.startswith('--source=')),str(ROOT/'public/models/b787_10.stl'))))
        subprocess.run([str(DESKTOP),'-B','-u','-m','analysis.r10_audit',str(job),str(source)],cwd=ROOT,env=desktop,check=True)
    subprocess.Popen([str(DESKTOP),'-B','-m','rebuild.r10_app',str(job)],cwd=ROOT,env=desktop)
    subprocess.run([str(DESKTOP),'-B','-m','rebuild.r10_web',str(job),'--port','5207'],cwd=ROOT,env=desktop,check=True)


if __name__=='__main__':
    if main() is False:raise SystemExit(1)
