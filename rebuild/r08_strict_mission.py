"""Release 08 official-engine run. Both viewer clients start this same worker."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import time
from . import r08_nav
from .r08_capture import digest, require, IDS
from .r08_hardware import validate

FLOOR=8*1024**3
ROOT=Path('D:/GrayMatter-runs')
PAIR=Path('F:/GrayMatter-runs')

def require_cuda():
    """Fail before mapping or physics when the requested CUDA device is missing."""
    import warp as wp
    if not wp.is_cuda_available():
        raise RuntimeError('CUDA unavailable. R08 acquisition requires the GPU.')
    device=wp.get_device('cuda:0')
    if not device.is_cuda:
        raise RuntimeError('R08 requires cuda:0')
    wp.set_device(device)
    return device


def admission(parent):
    primary=Path(parent).resolve(strict=True)
    require(primary==ROOT,'Select the paired primary run directory')
    from .split_storage import safe_dir, distinct
    distinct(safe_dir(primary),safe_dir(PAIR))
    py=Path(os.environ['GRAYMATTER_R08_PYTHON']).resolve(strict=True)
    require(py.is_file() and py.name.lower()=='python.exe','Set the trusted MJWarp Python interpreter')
    # Keep native producer admission authoritative, including its per-station guards.
    for location,needed in ((primary,FLOOR+3_750_000_000),(PAIR,FLOOR+9_700_000_000)):
        require(shutil.disk_usage(location).free>=needed,'Insufficient capacity for compact native acquisition')
    return py


def launch(source,job,progress):
    source=source.resolve(strict=True)
    job=job.resolve()
    python=admission(job.parent)
    require(not job.exists() and not (PAIR/job.name).exists(),'Choose unused paired storage')
    cmd=[str(python),'-B','-u','-m','rebuild.r08_strict_mission',str(source),str(job)]
    with subprocess.Popen(cmd,cwd=Path(__file__).resolve().parent.parent,stdout=subprocess.PIPE,
                          text=True,encoding='utf8',errors='replace',shell=False) as child:
        for line in child.stdout:
            progress(line.rstrip())
        if child.wait()!=0:
            raise RuntimeError('Strict worker stopped. See local terminal.')
    return r08_nav.read(job/'mission-result.json')


def validate_fixed(source,job):
    """Only a recorded compact fixed stage produced from this upload is eligible."""
    from .r08_fixed import inspect,correct_pose
    from .r08_compact import retained_path
    import numpy as np
    require(job.parent==ROOT,'Unexpected paired source')
    validate(IDS)
    out=job/'combined'
    run=r08_nav.read(out/'run.json')
    require(run.get('compact') and run['engine']=='mujoco_warp.rays' and
            run['installed_ids']==list(IDS) and len(run['passes'])==2 and not run['collisions'],
            'Missing native acquisition')
    total=0
    for seq,p in enumerate(run['passes']):
        folder=job/f'pass{seq}'
        req,raw,hashes=inspect(folder,seq)
        stage=r08_nav.read(folder/'fixed-stage.json')
        require(p['sequence']==seq and p['fixed_stage_sha256']==digest(folder/'fixed-stage.json')
                and stage['request_sha256']==digest(folder/'request.json')
                and req['upload_sha256']==digest(source) and req['engine']==run['engine']
                and req['grid']==[80555,32446] and req['ids']==list(IDS) and req['profile']=='1/1'
                and digest(folder/'run.json')==stage['sha256']['run.json'],'Changed acquisition')
        require(p['offset']==total and p['points']==raw['points'] and len(p['stations'])==len(IDS)
                and digest(folder/'evidence/mobile_support.npz')==hashes['evidence/mobile_support.npz'],
                'Changed pass or navigation support')
        for row,base in zip(p['stations'],raw['stations']):
            xyz,R=correct_pose(np.array(base['xyz']),np.array(base['rotation']),base['fit'])
            require(row['offset']==total+base['offset'] and all(row[k]==base[k] for k in
                    ('id','fit','secondary','retained','points','evidence','measured_sha256','xyz_sha256'))
                    and row['measured_sha256']==hashes[row['retained']]
                    and retained_path(folder,row).stat().st_size==8*row['points']
                    and row['fit']['measurement_sha256']==hashes[row['evidence']],'Changed station record')
            np.testing.assert_allclose(row['xyz'],xyz,atol=1e-9,rtol=0)
            np.testing.assert_allclose(row['rotation'],R,atol=1e-9,rtol=0)
        total+=p['points']
    require(total==run['points'] and run['stations']==run['passes'][0]['stations']
            and run['duration_s']==req['acquisition_window_s'],'Changed combined evidence')
    return run


def prepare_map(job,progress=print,*,destination=None):
    out=job/'combined'
    progress('Computing supported paths from the measured stations')
    r08_nav.support(job,destination=destination)
    from .r08_registration import ReferenceBuilder
    builder=ReferenceBuilder(out)
    r08_nav.build(job,observe_block=lambda cursor,points:builder.add(points),progress=progress,
                  destination=destination)
    return builder.finish()


def map_and_drive(source,job,backend,progress=print):
    from .r08_runner import mobile
    require(backend=='mujoco_warp','R08 acquisition requires CUDA')
    device=require_cuda()
    validate_fixed(source,job)
    require(shutil.disk_usage(job).free>FLOOR+240_000_000 and shutil.disk_usage(PAIR).free>FLOOR,
            'Not enough space to record guarded motion')
    progress(f'CUDA required for all sensor rays, device {device}. CPU motion safety and measured pose processing remain enabled.')
    reference=prepare_map(job,progress)
    return mobile(source,job,progress,backend=backend,reference=reference)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('source',type=Path)
    p.add_argument('job',type=Path)
    p.add_argument('--fixed-ready',action='store_true',help='Continue an already sealed official two-pass acquisition')
    a=p.parse_args()
    job=a.job.resolve()
    src=a.source.resolve(strict=True)
    import warp as wp
    wp.config.kernel_cache_dir=os.environ['WARP_CACHE_PATH']
    require_cuda()
    if not a.fixed_ready:
        from .r08_strict_capture import run
        run(src,job)
    started=time.monotonic()
    def log(text):
        message=f'{time.monotonic()-started:.2f}s {text}'
        print(message,flush=True)
        with (job/'mission-progress.log').open('a',encoding='utf8') as f:
            print(message,file=f)
    map_and_drive(src,job,'mujoco_warp',log)
