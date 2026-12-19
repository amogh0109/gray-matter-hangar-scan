"""Opt-in R14 18-head runner, isolated to a dedicated worker process.

Existing releases retain their exact 15-head source and default reservation.
The 18-head hypothesis requires explicit approval of factory-product accounting.
"""
import argparse
import hashlib
import importlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from .r08_capture import digest, require
from .r11_runner import PoweredScene
from .r11_power import engineering
from .r11_storage import configuration, runtime_environment
from .r10_manual import ROOT, GPU, DESKTOP
from .r10_native_capture import admission
from . import r08_hardware

CONFIG=ROOT/'research/industrial/release14/conditional-18.json'
DEFAULT_IDS=r08_hardware.STATION_IDS
IDS=(1,2,3,4,5,6,7,8,9,11,12,13,14,15,16,17,18,19)


def load():
    value=json.loads(CONFIG.read_bytes())
    require(value['active'] is False and value['physical_dispatch'] is False and
            tuple(value['station_ids'])==IDS and tuple(s['id'] for s in value['stations'])==IDS and
            value['scanner']['count']==18 and value['wrist']['count']==1 and
            sum(d['quantity'] for d in value['factory_integrated_group']['devices'])==4 and
            value['factory_integrated_group']['count']==1 and
            value['conservative_perception_count']==23 and value['conditional_product_count']==20,
            'Invalid conditional 18-head inventory')
    sha=hashlib.sha256(json.dumps(value['stations'],sort_keys=True,separators=(',',':')).encode()).hexdigest()
    require(sha==value['layout_sha256'],'Changed proposed physical layout')
    base=PoweredScene.load('s04')
    require(base.layout_sha256==value['original_layout_sha256'] and
            base.placements==[s for s in value['stations'] if s['id'] in DEFAULT_IDS],
            'Conditional layout must preserve every original 15-head fixture')
    r08_hardware.validate(DEFAULT_IDS)
    return value,base


def checked_ids(ids):
    """Preserve uniqueness/retired-ID checks; only this exact configured set is eligible."""
    ids=list(ids)
    require(1<=len(ids)<=len(IDS) and
            all(type(s) is int and s in IDS for s in ids) and len(ids)==len(set(ids)),
            'Invalid conditional 18-head station IDs')
    return ids


def inspect(root,sequence):
    """Same sealed fixed-stage checks, with explicit 18-head fixture total."""
    from .r08_fixed import read, LAYOUT
    seal=read(root/'fixed-stage.json')
    require(digest(root/'request.json')==seal['request_sha256'],'Changed capture request')
    hashes=seal['sha256']
    for name in ('run.json','physics-seating.json'):
        require(digest(root/name)==hashes[name],'Broken seal: '+name)
    req=read(root/'request.json');run=read(root/'run.json');seats=read(root/'physics-seating.json')
    require(not req['check_only'] and req['sequence']==run['sequence']==sequence and
            req['layout']==run['layout']==LAYOUT and req['profile']==run['profile']=='1/1' and
            req['grid']==[80555,32446] and req['seed']==run['native_seed'] and
            req['ids']==run['installed_ids']==list(IDS) and
            [s['id'] for s in run['stations']]==list(IDS),'Unexpected full native acquisition')
    require(seats['verified'] and len(seats['planned_seating'])==3*len(IDS) and
            len(seats['power_seating'])==len(IDS) and not seats['collisions'] and not run['collisions'],
            'Unverified 18-head seats or contact')
    require(run['points']==sum(s['points'] for s in run['stations']),'Station totals disagree')
    return req,run,hashes


def activate():
    """Bind the exact optional ID contract before imports in this isolated process.

    Changes are in-memory only; old source hashes and other workers stay intact.
    The new source/config hashes bind these differences to every measurement.
    """
    names=('r08_capture','r08_fixed','r10_native_capture','r10_evidence',
           'r10_power','r10_detail','r11_adaptive','r11_runner','r08_drive',
           'r08_strict_mission')
    modules=[(name,importlib.import_module('rebuild.'+name)) for name in names]
    for name,module in modules:
        require(getattr(module,'IDS',DEFAULT_IDS)==DEFAULT_IDS,'Unexpected default ID contract: '+name)
        if hasattr(module,'IDS'):module.IDS=IDS
    from . import p40_trial, r11_powered_scene, mobile_clearance, r08_plan, r08_fixed, r10_evidence
    require(p40_trial.R08_IDS==r11_powered_scene.R08_IDS==DEFAULT_IDS,'Unexpected original fixture contract')
    p40_trial.R08_IDS=IDS;r11_powered_scene.R08_IDS=IDS
    mobile_clearance.checked_ids=checked_ids;r08_plan.checked_ids=checked_ids
    r08_fixed.inspect=inspect;r10_evidence.inspect=inspect


class ExtendedPoweredScene(PoweredScene):
    @classmethod
    def from_checked(cls,config,base):
        value=cls.__new__(cls)
        value.__dict__.update(base.__dict__)
        value.placements=config['stations'];value.layout_sha256=config['layout_sha256']
        value.variant='s04-plus18'
        value.qualification=dict(base.qualification,head_count=len(IDS),layout_variant=value.variant,
               physical_layout_sha256=value.layout_sha256,conditional_inventory_sha256=digest(CONFIG),
               factory_product_count=config['conditional_product_count'],conservative_count=config['conservative_perception_count'],
               actual_product_variant_unverified=True,scope='Conditional 18-head engineering, physical dispatch disabled')
        return value

    def audit(self,record):
        require(record.get('verified') is True and len(record.get('planned_seating',[]))==3*len(IDS) and
                not record.get('collisions') and len(record.get('power_seating',[]))==len(IDS),
                'Conditional 18-head fixture seating or clearance failed')
        record['counting_evidence']=self.qualification

    def identity(self):
        result=super().identity()
        for path in (CONFIG,Path(__file__),
                     *[Path(__file__).with_name(n+'.py') for n in ('r14_fixed','r14_manual','r14_runner',
                        'r14_native_gain','r14_wrist_footprint','r14_wrist_support')]):
            result[path.relative_to(ROOT).as_posix()]=digest(path)
        return result


def host_scene(adapter,source):
    """Compile real registered fixtures/optional actual object, no ray acquisition."""
    from . import native
    placements=native.rig(adapter.placements,42017)
    model=native.scene(source,placements,adapter.provider)
    record=adapter.provider.inspect_seating(model)
    adapter.audit(record)
    require(len(placements)==18,'Conditional scene fixture count')
    print('Host MuJoCo scene audit:',dict(geoms=model.ngeom,tripod_seats=len(record['planned_seating']),
                dock_seats=len(record['power_seating']),unexpected=len(record['collisions']),
                raw_contacts=len(record['raw_events'])),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',type=Path,default=ROOT/'public/models/b787_10.stl')
    p.add_argument('--output-volume',type=Path,required=True)
    p.add_argument('--job',type=Path)
    p.add_argument('--surveys',type=int,choices=(1,2),default=2)
    p.add_argument('--scenario',choices=('nominal','max'),default='nominal')
    p.add_argument('--anchors',type=int,default=1024)
    p.add_argument('--logical-windows',type=int,default=192)
    p.add_argument('--check',action='store_true')
    p.add_argument('--scene-check',action='store_true',help='Host-only actual object/fixture contact scene compile')
    p.add_argument('--run',action='store_true',help='Manual launch, requires distinct explicit product approval')
    p.add_argument('--approve-factory-product-count',action='store_true')
    p.add_argument('--worker',action='store_true',help=argparse.SUPPRESS)
    p.add_argument('--replay',type=Path,help='Existing conditional 18-head replay')
    p.add_argument('--desktop',action='store_true')
    p.add_argument('--port',type=int,default=5211)
    p.add_argument('--evaluate',action='store_true')
    a=p.parse_args()
    require(128<=a.anchors<=1024 and 1<=a.logical_windows<=384,'Bounded native planning configuration')
    config,base=load()
    primary,_,storage=configuration(output=a.output_volume,external_only=True)
    if a.replay:
        import runpy
        activate()
        recorded=json.loads((a.replay/'fixed/run.json').read_bytes())
        require(recorded['installed_ids']==list(IDS) and recorded['physical_layout_sha256']==config['layout_sha256'],
                'Wrong conditional replay')
        app='rebuild.r10_app' if a.desktop else 'rebuild.r10_web'
        sys.argv=[app,str(a.replay)]+([] if a.desktop else ['--port',str(a.port)])
        runpy.run_module(app,run_name='__main__')
        return
    adapter=ExtendedPoweredScene.from_checked(config,base)
    adapter.storage=storage;adapter.anchor_count=a.anchors;adapter.logical_windows=a.logical_windows
    power=engineering(scenario=a.scenario)
    power.update(verified_for_simulation=True,powered_scene_qualification=adapter.qualification)
    adapter.power=power
    job=(a.job or primary/('r14-plus18-'+time.strftime('%Y%m%d-%H%M%S'))).resolve()
    require(job.parent==primary and not job.exists(),'Exclusive unused external job required')
    source=a.source.resolve(strict=True)
    from .r10_detail import COARSE_SECONDS,DETAIL_SECONDS
    from .r10_power import begin,window_allowance
    activate()
    n=window_allowance(begin(a.surveys,power),1,COARSE_SECONDS,DETAIL_SECONDS)
    admission(job,a.surveys,4,n>0,storage)
    print('HOLD unless explicitly approved: 18+4+1=23 conservatively; 18+1+1=20 only for the factory bundled product.',
          'Installed IDs:',IDS,'survey count:',a.surveys,'detail allowance per head:',n,flush=True)
    if a.scene_check:
        host_scene(adapter,source)
    if a.check or a.scene_check or not (a.run or a.worker):
        print('Read-only host check complete. No native acquisition started.',flush=True)
        return
    raise RuntimeError('18-head acquisition disabled by the operator decision to retain the 15-head rover-only configuration')
    require(a.approve_factory_product_count,'Separate explicit factory-product count approval required')
    if not a.worker:
        require(sys.stdin.isatty(),'Operator must run the approved conditional profile manually')
        env=runtime_environment(primary,True)
        env['GRAYMATTER_R14_PLUS18_MANUAL']='1'
        command=[str(GPU),'-B','-u','-m','rebuild.r14_18_runner','--worker','--approve-factory-product-count',
                 '--output-volume',str(primary),'--source',str(source),'--job',str(job),
                 '--surveys',str(a.surveys),'--scenario',a.scenario,'--anchors',str(a.anchors),
                 '--logical-windows',str(a.logical_windows)]
        subprocess.run(command,cwd=ROOT,env=env,check=True)
        if a.evaluate:
            subprocess.run([str(DESKTOP),'-B','-u','-m','analysis.r10_audit',str(job),str(source)],
                           cwd=ROOT,env=runtime_environment(primary,False),check=True)
        print('R14 conditional replay available from',job,flush=True)
        return
    require(os.getenv('GRAYMATTER_R14_PLUS18_MANUAL')=='1','Manual operator launch required')
    adapter.qualification['operator_product_count_approved']=True
    adapter.power['powered_scene_qualification']=adapter.qualification
    # The strict capture module is imported only in the actual CUDA worker.
    from . import r08_strict_capture
    r08_strict_capture.IDS=IDS
    r08_strict_capture.SECOND_IDS=tuple(s for s in IDS if s not in (1,5))
    from .r14_manual import execute
    execute(source,job,adapter,power,a.surveys)


if __name__=='__main__':
    main()
