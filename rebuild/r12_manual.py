"""Explicit manual launcher; default invocation performs a host check only."""
import os
from pathlib import Path
import subprocess
import sys
import time

from .r10_manual import GPU,ROOT
from .r11_storage import runtime_environment
from .r12_runner import main as check


def main():
    args=sys.argv[1:]
    if '--continue-robot' in args and not any(a=='--job' or a.startswith('--job=') for a in args):
        root=Path(args[args.index('--output-volume')+1] if '--output-volume' in args else
                  next(a.split('=',1)[1] for a in args if a.startswith('--output-volume=')))
        args.extend(['--job',str(root/('r12-continuation-'+time.strftime('%Y%m%d-%H%M%S')))])
    if '--run' not in args:
        return check(args)
    if '--check' in args:
        raise ValueError('Choose --check or --run, not both')
    check([a for a in args if a!='--run'])
    root=Path(args[args.index('--output-volume')+1] if '--output-volume' in args else
              next(a.split('=',1)[1] for a in args if a.startswith('--output-volume=')))
    env=runtime_environment(root,True)
    env['GRAYMATTER_R12_MANUAL']='1'
    subprocess.run([str(GPU),'-B','-u','-m','rebuild.r12_runner',*args],cwd=ROOT,env=env,check=True)


if __name__=='__main__':
    main()
