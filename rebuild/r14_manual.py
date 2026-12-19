"""Manual fresh R14 engineering mission. All native acquisition is GPU-required."""
import argparse
from pathlib import Path
import os
import subprocess
import sys
import time

from .r08_capture import require, save, digest
from .r11_runner import PoweredScene
from .r11_power import engineering
from .r11_storage import configuration, budget, runtime_environment
from .r10_runner import fresh_admission
from .r10_manual import ROOT, GPU, DESKTOP

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',type=Path,default=ROOT/'public/models/b787_10.stl')
    p.add_argument('--output-volume',type=Path,required=True)
    p.add_argument('--job',type=Path)
    p.add_argument('--layout',choices=('s04','original'),default='s04')
    p.add_argument('--scenario',choices=('nominal','max'),default='nominal')
    p.add_argument('--surveys',type=int,choices=(1,2),default=2)
    p.add_argument('--logical-windows',type=int,default=192)
    p.add_argument('--anchors',type=int,default=1024)
    p.add_argument('--check',action='store_true')
    p.add_argument('--worker',action='store_true',help=argparse.SUPPRESS)
    p.add_argument('--evaluate',action='store_true')
    a=p.parse_args()
    require(128<=a.anchors<=1024 and 1<=a.logical_windows<=384,'Bounded native planning configuration')
    primary,_,storage=configuration(output=a.output_volume,external_only=True)
    job=(a.job or primary/('r14-fresh-'+time.strftime('%Y%m%d-%H%M%S'))).resolve()
    source=a.source.resolve(strict=True)
    require(job.parent==primary,'Exclusive external project job required')
    adapter=PoweredScene.load(a.layout)
    adapter.storage=storage;adapter.anchor_count=a.anchors;adapter.logical_windows=a.logical_windows
    power=engineering(scenario=a.scenario)
    power.update(verified_for_simulation=True,powered_scene_qualification=adapter.qualification)
    adapter.power=power
    fresh_admission(job,4,a.surveys,power,storage)
    print('R14 storage estimate:',budget(job,storage,a.surveys,4,a.logical_windows,1000,200),flush=True)
    print('R14 layout:',a.layout,'power:',a.scenario,'surveys:',a.surveys,'object:',source.name,flush=True)
    if a.check:
        print('Host admission only. No GPU capture started.',flush=True);return
    if not a.worker:
        require(sys.stdin.isatty(),'Fresh mission must be manually launched from a terminal')
        env=runtime_environment(primary,True)
        env['GRAYMATTER_R14_MANUAL']='1'
        subprocess.run([str(GPU),'-B','-u','-m','rebuild.r14_manual','--worker','--source',str(source),
             '--output-volume',str(primary),'--job',str(job),'--layout',a.layout,'--scenario',a.scenario,
             '--surveys',str(a.surveys),'--anchors',str(a.anchors),'--logical-windows',str(a.logical_windows)],cwd=ROOT,env=env,check=True)
        if a.evaluate:
            subprocess.run([str(DESKTOP),'-B','-u','-m','analysis.r10_audit',str(job),str(source)],
                           cwd=ROOT,env=runtime_environment(primary,False),check=True)
        print('Replay: .venv-rebuild/Scripts/python.exe -B -m rebuild.r10_app "'+str(job)+'"',flush=True)
        print('Web: .venv-rebuild/Scripts/python.exe -B -m rebuild.r10_web "'+str(job)+'" --port 5207',flush=True)
        return
    require(os.getenv('GRAYMATTER_R14_MANUAL')=='1','Manual operator launch required')
    execute(source,job,adapter,power,a.surveys)


def execute(source,job,adapter,power,surveys):
    """Shared fresh pipeline for an explicitly selected, validated scene."""
    from .r14_fixed import fresh
    from .r14_runner import rover
    from .r10_index import build
    from .r10_native_capture import PRIMARY_SPARE
    from .r10_export import seal
    start=time.monotonic()
    def progress(message):
        line=f'{time.monotonic()-start:.2f}s {message}'
        print(line,flush=True)
        if job.exists():
            with (job/'progress.log').open('a',encoding='utf8') as f:f.write(line+'\n')
    manifest=fresh(source,job,progress,adapter,power,surveys=surveys)
    fixed=job/'fixed';fixed.mkdir()
    save(fixed/'run.json',manifest)
    ref,patches,sample,rows=build(manifest,fixed,progress,probe=False,reserve_extra=PRIMARY_SPARE)
    del sample,rows
    rover(source,job,manifest,ref,patches,adapter,[],43200-manifest['duration_s'])
    result=seal(job)
    print('Sealed R14 native cloud:',result,flush=True)

if __name__=='__main__':
    main()
