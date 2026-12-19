"""Opt-in fresh powered engineering runner; never imports or reuses staged maps."""
import argparse
import hashlib
import importlib
import json
import os
from pathlib import Path
import sys
import time
from importlib.metadata import version

import numpy as np
from .r08_capture import IDS,require,digest
from .r10_power import begin,remaining,window_allowance
from .r11_power import engineering
from .r10_runner import PRIMARY,fresh_admission,launch

ROOT=Path(__file__).resolve().parents[1]


class PoweredScene:
    """Explicit physics and known-fixture masking boundary for the separate R11 model."""
    def __init__(self,provider,variant='original'):
        self.provider=provider
        self.power=None
        # Scene qualification is independent of a workstation's storage roots.
        # The fresh runner supplies its explicitly admitted storage profile.
        self.storage=None
        self.logical_windows=96
        self.anchor_count=4096
        required=('mjcf_parts','inspect_seating','keep_measured','station_power_meshes')
        require(all(callable(getattr(provider,name,None)) for name in required),'Incomplete powered scene API')
        path=ROOT/'research/industrial/release11/powered-scene.json'
        configuration=json.loads(path.read_bytes())
        receipt_path=(ROOT/configuration['receipt']).resolve(strict=True)
        require(receipt_path.is_relative_to(ROOT),'Powered audit receipt must stay within the repository')
        self.audit_receipts={receipt_path:configuration['receipt_sha256']}
        require(digest(receipt_path)==configuration['receipt_sha256'] and
                digest(ROOT/configuration['layout_source'])==configuration['layout_sha256'],
                'Changed powered engineering audit receipt or layout')
        receipt=json.loads(receipt_path.read_bytes())
        self.audit(receipt['audit'])
        self.variant=variant
        self.placements=configuration['stations']
        self.variant_source=None
        qualification_digest=configuration['receipt_sha256']
        if variant=='s04':
            self.variant_source=ROOT/'research/industrial/release09/fixed-view-candidates.json'
            variants=json.loads(self.variant_source.read_bytes())
            candidate=next(v for v in variants['variants'] if v['name']=='R09-preinstall-option-1')
            alternate=ROOT/'research/industrial/release11/audit-receipts/s04-powered-seating.json'
            qualification_digest='77547181be2a14453fb5e5289a91a45e4459f53edd111b06bb141082dd62b446'
            require(digest(alternate)==qualification_digest,'Changed powered S04 seating audit')
            self.audit_receipts[alternate]=qualification_digest
            checked=json.loads(alternate.read_bytes());self.audit(checked['audit'])
            self.placements=candidate['stations']
            require(checked['variant']==candidate['name'] and checked['station']==candidate['candidate_xyz'] and
                all(a==b or a['id']==b['id']==4 for a,b in zip(configuration['stations'],self.placements,strict=True)),
                'Unverified S04 alternate layout')
        else:require(variant=='original','Unexpected powered layout variant')
        self.layout_sha256=hashlib.sha256(json.dumps(self.placements,sort_keys=True,separators=(',',':')).encode()).hexdigest()
        self.qualification=dict(verified=configuration['engineering_geometry_verified'],
            head_count=len(configuration['stations']),physical_ready=configuration['physical_ready'],
            configuration_sha256=digest(path),receipt_sha256=qualification_digest,layout_variant=variant,
            physical_layout_sha256=self.layout_sha256,
            scope=receipt['scope'])
        q=self.qualification
        require(q.get('verified') is True and q.get('head_count')==len(IDS) and
                q.get('physical_ready') is False,'Powered scene qualification is incomplete')

    @classmethod
    def load(cls,variant='original'):
        return cls(importlib.import_module('rebuild.r11_powered_scene'),variant)

    def identity(self):
        from .r08_strict_capture import identity
        hashes=identity()
        configuration=ROOT/'research/industrial/release11/powered-scene.json'
        require(digest(configuration)==self.qualification['configuration_sha256'],'Changed powered scene qualification')
        for path in (Path(self.provider.__file__),configuration,
                     ROOT/'research/industrial/release09/p40-extended-power.json',
                     ROOT/'research/industrial/release11/power-timing-evidence.json',
                     ROOT/'research/industrial/release11/wrist-power-evidence.json',ROOT/'rebuild/r08_inventory.json',
                     ROOT/'research/industrial/release11/compression-allocation-audit.json',
                     ROOT/'research/industrial/release11/retention-budget-evidence.json'):
            hashes[path.relative_to(ROOT).as_posix()]=digest(path)
        for path,expected in self.audit_receipts.items():
            actual=digest(path)
            require(actual==expected,'Changed portable powered audit receipt')
            hashes[path.relative_to(ROOT).as_posix()]=actual
        if self.variant_source:
            hashes[self.variant_source.relative_to(ROOT).as_posix()]=digest(self.variant_source)
        for name in ('r11_runner','r11_power','r11_smoke','r11_adaptive','r11_mobile_energy','r11_storage','r10_dense_detail_plan','r09_detail_campaign_refine',
                     'r09_density_probe','r10_runner','r10_incremental','r10_detail','r10_native_capture','r10_evidence','r10_power','r10_export'):
            path=Path(__file__).with_name(name+'.py')
            hashes[path.relative_to(ROOT).as_posix()]=digest(path)
        path=Path(__file__).with_name('mobile_physics.py')
        hashes[path.relative_to(ROOT).as_posix()]=digest(path)
        return hashes

    def audit(self,record):
        require(record.get('verified') is True and len(record.get('planned_seating',[]))==45 and
                not record.get('collisions') and len(record.get('power_seating',[]))==15,
                'Powered fixture seating or clearance audit failed')

    def prepare(self,source):
        from .r08_strict_capture import ENGINE,RESERVE
        from .r08_capture import LAYOUT,SEED
        from . import native,scene_layout
        os.environ['GRAYMATTER_LAYOUT']=LAYOUT
        cfg,grid,meta=native.sensor_settings()
        placements=self.placements
        require(tuple(s['id'] for s in placements)==IDS and all(not s['inverted'] for s in placements),
                'Invalid powered head inventory')
        require(tuple(map(len,grid))==(80555,32446),'Unexpected full native mode')
        meta.update(verified_seats=3*len(IDS),raster_storage='none',cuda_buffers=1,
            ray_engine=ENGINE,mujoco_warp=version('mujoco-warp'),warp=version('warp-lang'),
            mujoco=native.mj.__version__,physical_grid=list(map(len,grid)))
        request=dict(layout=LAYOUT,ids=list(IDS),profile='1/1',seed=SEED,grid=meta['physical_grid'],
           rays=len(IDS)*meta['rays_per_station'],reserve_bytes=RESERVE,check_only=False,
           upload_sha256=digest(source),engine=ENGINE,libs={k:meta[k] for k in ('mujoco','mujoco_warp','warp')})
        rig=native.rig(placements,SEED)
        model=native.scene(source,rig,self.provider)
        audit=self.provider.inspect_seating(model)
        self.audit(audit)
        audit=dict(audit,render_rig=[[int(s),np.asarray(x).tolist(),np.asarray(R).tolist()] for s,x,R in rig])
        request=dict(request,source_hashes=self.identity(),hardware_profile='r11-geb271-v1',
                     physical_dispatch=False,powered_qualification=self.qualification,
                     storage_admission=self.storage,
                     layout_variant=self.variant,physical_layout_sha256=self.layout_sha256,
                     installed_layout=self.placements)
        if self.power is not None:
            request['powered_energy_profile']=self.power
            meta['external_power_engineering_profile']=self.power
        return cfg,grid,meta,request,rig,model,audit

    def mobile(self,source):
        import math
        from .r08_drive import CONFIG,LAUNCH,LAYOUT,SEED,SAFETY,add_arm,attach
        from .mobile_physics import scene
        cfg=CONFIG['test_only'];rng=np.random.default_rng(811)
        launch=LAUNCH+rng.normal(0,cfg['initial_xy_sigma_m'],2)
        yaw=rng.normal(0,math.radians(cfg['initial_yaw_sigma_deg']))
        audit={}
        model,data=scene(source,launch,yaw,layout=LAYOUT,seed=SEED,expected_ids=IDS,
            instrument='Leica ScanStation P40',support_audit=audit,mobile_profile=SAFETY,
            arm_builder=lambda root:add_arm(root,tool=attach),fixture_provider=self.provider,
            fixture_placements=self.placements)
        self.audit(audit)
        return model,data,audit

    def keep_measured(self,points,heads,margin,rotations=None):
        require(rotations is not None and np.asarray(rotations).shape==(len(heads),3,3),
                'Powered fixture masking requires measured head orientations')
        mask=np.asarray(self.provider.keep_measured(points,heads,margin,estimated_rotations=rotations))
        require(mask.shape==(len(points),) and mask.dtype==np.bool_,'Invalid powered fixture measurement mask')
        return mask

    def scan_window(self,scene,filt,setup,cfg,window,estimate,heads,margin,tables,folder,branch,*,estimated_rotations,
                    physics_witness=None,sequence=2,compressed=False,storage_folder=None,allocator=None):
        """Use existing native optical response and filter, with the powered fixture mask."""
        from .r09_detail_capture import sample,filter_rectangle,COLS,ROWS,guard
        from .r08_fixed import transform
        from . import native
        from research.industrial.p40_gst_checks import keep_measured
        sid=setup[0]
        pose,fit,nav=estimate
        filename=f'{branch}-S{sid:02}.ranges.zlib' if compressed else f'{branch}-S{sid:02}.bin'
        destination=storage_folder or folder
        c0,c1,r0,r1=window
        n=r1-r0
        valid=count=0
        raw=hashlib.sha256();xyz=hashlib.sha256()
        start,background=scene.total,filt.map.total
        tick=time.monotonic()
        from .r10_native_store import Writer,Records
        from .r10_native_capture import FLOOR,PRIMARY_SPARE
        def capacity(path,extra):
            if allocator:return allocator.guard(path,extra)
            import shutil
            require(shutil.disk_usage(path).free>=FLOOR+PRIMARY_SPARE+extra,'Compressed adaptive window reserve')
        writer=Writer(destination/filename,capacity) if compressed else None
        file=None if compressed else (destination/filename).open('xb')
        complete=False
        try:
            for c in range(c0,c1,128):
                end=min(c+128,c1)
                if allocator:allocator.guard(destination,128*n*8+1_000_000)
                else:guard(destination,128*n*8+1_000_000)
                rectangle=[c,end,r0,r1]
                block=sample(scene,setup,cfg,rectangle,(COLS,ROWS),sequence)
                if physics_witness is not None:physics_witness(scene)
                valid+=int(np.count_nonzero(block>0))
                chosen=filter_rectangle(filt,pose,rectangle,block)
                if not len(chosen):continue
                rec=np.empty(len(chosen),native.EVIDENCE)
                col,row=np.divmod(chosen,n)
                rec['ray_index']=(c+col)*ROWS+r0+row
                rec['range_m']=block.ravel()[chosen]
                points=native.project(tables,rec['ray_index'],rec['range_m'],pose)
                keep=keep_measured(points,heads,margin)&self.keep_measured(points,heads,margin,estimated_rotations)
                rec=rec[keep];points=transform(points[keep],fit)
                raw.update(rec);xyz.update(points)
                if writer:writer.append(rec)
                else:require(file.write(rec)==rec.nbytes,'Short powered measured record write')
                count+=len(rec)
            complete=True
        finally:
            stored=writer.close(complete) if writer else None
            if file:file.close()
        rays=(c1-c0)*n
        require(scene.total-start==rays==filt.map.total-background,'Powered detail ray tally mismatch')
        record=dict(branch=branch,id=sid,window=window,rays=rays,valid=valid,points=count,
            raw=filename,raw_sha256=raw.hexdigest(),xyz_sha256=xyz.hexdigest(),evidence=nav,fit=fit,
            xyz=pose.origin.tolist(),rotation=pose.rotation.tolist(),wall_s=time.monotonic()-tick,noise_sequence=sequence)
        if stored:
            require(stored['raw_sha256']==raw.hexdigest(),'Powered compressed raw hash mismatch')
            record.update(stored)
            h=hashlib.sha256()
            record['raw_path']=str((destination/filename).resolve())
            with Records(record) as checks:
                for start in range(0,count,500000):h.update(checks.slice(start,min(count,start+500000)))
            require(h.hexdigest()==raw.hexdigest(),'Powered compressed window replay mismatch')
        else:require(digest(destination/filename)==raw.hexdigest(),'Powered detail retained hash mismatch')
        return record


def main(argv=None,*,preflight_only=False):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',type=Path,help='Arbitrary input STL (default local example if supplied)')
    parser.add_argument('--job',type=Path,default=None)
    parser.add_argument('--storage-root',type=Path,action='append',default=[],help='Existing dedicated directory on a newly authorized external volume; repeatable')
    parser.add_argument('--primary-root',type=Path,help='Primary job/metadata/rover volume; must be a verified authorized root')
    parser.add_argument('--output-volume',type=Path,help='Existing dedicated output directory; also authorizes its new physical volume')
    parser.add_argument('--external-only',action='store_true',help='Use only explicit --storage-root directories for all new retained job data')
    parser.add_argument('--budget-windows',type=int,default=369,help='Capacity planning comparison only; does not cap autonomous selection')
    parser.add_argument('--budget-rover-views',type=int,default=100,help='Capacity planning comparison only; does not cap the rover')
    parser.add_argument('--windows',type=int,default=4,help='Windows per storage allocation within a larger logical adaptive stage')
    parser.add_argument('--logical-windows',type=int,default=96,help='Measured ranked windows per logical stage (allocation stays separate)')
    parser.add_argument('--anchors',type=int,default=4096,help='Maximum measured native-confirmation anchors per logical stage')
    parser.add_argument('--surveys',type=int,choices=(1,2),default=2)
    parser.add_argument('--scenario',choices=('nominal','max'),default='nominal')
    parser.add_argument('--layout',choices=('original','s04'),default='original',help='Preinstalled fixture selection, fixed for the entire new job')
    parser.add_argument('--usable-fraction',type=float,default=.8)
    parser.add_argument('--reserve-fraction',type=float,default=.05)
    parser.add_argument('--startup-s',type=float,default=60.)
    parser.add_argument('--stage-overhead-s',type=float,default=20.)
    parser.add_argument('--timing-factor',type=float,default=2.)
    parser.add_argument('--check',action='store_true')
    a=parser.parse_args(argv)
    require(1<=a.logical_windows<=384 and 128<=a.anchors<=8192 and a.windows>0 and a.budget_windows>0 and a.budget_rover_views>0,
            'Invalid adaptive logical or storage allocation settings')
    a.check=a.check or preflight_only
    explicit_source=a.source is not None
    a.source=a.source or ROOT/'public/models/b787_10.stl'
    if explicit_source or not a.check:
        require(a.source.is_file(),'Input STL does not exist: '+str(a.source))
    from .engine_scene import HANGAR
    require(HANGAR.is_file(),'Supply the organizer Hangar_model.stl at public/models/Hangar_model.stl')
    from .r11_storage import configuration,budget
    primary_hint=a.primary_root
    if a.job and primary_hint is None and a.output_volume is None:primary_hint=a.job.resolve().parent
    primary,_,storage=configuration(a.storage_root,primary_hint,a.output_volume,a.external_only)
    job=(a.job or primary/('r11-'+time.strftime('%Y%m%d-%H%M%S'))).resolve()
    require(job.parent==primary,'Explicit job directory must be directly within the selected primary volume root')
    power=engineering(scenario=a.scenario,usable_fraction=a.usable_fraction,reserve_fraction=a.reserve_fraction,
        startup_s=a.startup_s,stage_overhead_s=a.stage_overhead_s,timing_factor=a.timing_factor)
    from .r10_detail import COARSE_SECONDS,DETAIL_SECONDS
    ledger=begin(a.surveys,power)
    print(json.dumps(dict(power=power,post_survey_seconds=remaining(ledger,1),
        first_stage_per_head_window_allowance=window_allowance(ledger,1,COARSE_SECONDS,DETAIL_SECONDS),
        post_survey_nominal_wh=ledger['energy_scenarios']['nominal']['remaining_above_reserve_wh']['1'],
        post_survey_max_wh=ledger['energy_scenarios']['maximum']['remaining_above_reserve_wh']['1']),indent=2))
    holds=[]
    print('Storage forecast:',json.dumps(storage))
    capacity=budget(job,storage,a.surveys,a.windows,a.logical_windows,a.budget_windows,a.budget_rover_views)
    print('Adaptive/rover capacity estimate:',json.dumps(capacity))
    if capacity['extra_capacity_needed_forecast'] or capacity['primary_additional_needed_forecast']:
        print(f"CAPACITY NOTE: forecast remaining after base {capacity['remaining_after_forecast_base']/1e9:.3f} GB; "
              f"after first {a.windows}-window allocation {capacity['remaining_after_first_allocation']/1e9:.3f} GB. "
              f"For {a.budget_windows} windows plus {a.budget_rover_views} rover views, extra capacity forecast "
              f"{capacity['extra_capacity_needed_forecast']/1e9:.3f} GB aggregate, with "
              f"{capacity['primary_additional_needed_forecast']/1e9:.3f} GB primary shortfall before reallocating heads. "
              'Initial admission is not a full comparison-budget pass; adaptive/rover acquisition may stop early.')
    try:fresh_admission(job,a.windows,a.surveys,power,storage)
    except ValueError as exc:holds.append(str(exc))
    try:
        adapter=PoweredScene.load(a.layout)
        adapter.logical_windows=a.logical_windows;adapter.anchor_count=a.anchors
        adapter.storage=storage
        print('Powered model qualification:',json.dumps(adapter.qualification))
        if not a.check:adapter.identity()
    except (ModuleNotFoundError,ValueError,OSError) as exc:
        holds.append('Powered scene: '+str(exc))
    if window_allowance(ledger,1,COARSE_SECONDS,DETAIL_SECONDS)<1:
        holds.append('Powered adaptive stage cannot be admitted')
    if holds:
        print('R11 HOLD:', '; '.join(holds))
        if a.check:return False
        raise RuntimeError('R11 admission held; see preceding reasons')
    if a.check:
        print('R11 engineering preflight passed. Physical readiness remains unresolved; no acquisition started.')
        return True
    require(os.getenv('GRAYMATTER_R11_MANUAL')=='1' and (sys.stdin.isatty() or os.getenv('GRAYMATTER_R11_UPLOAD')=='1'),
            'R11 full run requires manual operator launch')
    power=dict(power,verified_for_simulation=True,powered_scene_qualification=adapter.qualification)
    adapter.power=power
    launch(a.source,job,a.windows,surveys=a.surveys,power=power,adapter=adapter)
    return True


if __name__=='__main__':
    if main() is False:raise SystemExit(1)
