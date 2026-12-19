"""Run remaining repeat stations serially after S01. No scoring inputs or controller."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time


def remaining(release,run,root):
    if not __debug__:
        raise RuntimeError('Do not disable verification')
    start=time.monotonic()
    ids=[*range(1,10),*range(11,18)]
    driver=Path(__file__).with_name('coverage07_repeat.py')
    if os.environ.get('GRAYMATTER_LAYOUT','trial-p40-gst')!='trial-p40-gst':
        raise ValueError('Unexpected alternative layout')
    for sid in ids:
        dest=root/f'repeat{sid:02}'
        if (dest/'repeat.json').is_file():
            stamp=json.loads((dest/'repeat.json').read_text())
            if (stamp['station']!=sid or stamp['sequence']!=1 or stamp['seed']!=42017
                or stamp['ray_count']!=2613687530 or not (dest/'fit.json').is_file()):
                raise RuntimeError('Invalid prior repeat')
            print('Existing sealed exposure',sid,flush=True)
            continue
        if sid==1 or dest.exists():
            raise RuntimeError(f'Check missing or incomplete S{sid:02} before resuming')
        free=shutil.disk_usage(root).free
        print(time.strftime('%Y-%m-%d %H:%M:%S'),'S%02d'%sid,'free',free,flush=True)
        if free<32*1024**3:
            raise OSError('Retain disk margin. Pause before next exposure.')
        subprocess.run([sys.executable,'-B',str(driver),str(release),str(run),str(dest),str(sid)],
                       check=True)
    print('Repeat sweeps finished',round(time.monotonic()-start,3),'seconds',flush=True)

if __name__=='__main__':
    remaining(*map(Path,sys.argv[1:]))
