"""Bounded host tests; no GPU or simulator acquisition."""
import unittest
import os
import json
import hashlib
import shutil
import tempfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from .r11_power import engineering
from .r10_power import begin,debit,remaining,window_allowance,stage_seconds,powered_idle
from .r11_runner import PoweredScene


class Energy(unittest.TestCase):
    def test_external_only_power_and_complete_shared_stage(self):
        p=engineering(scenario='max')
        self.assertEqual(p['catalogue_capacity_wh'],248.64)
        self.assertAlmostEqual(p['usable_wh'],198.912)
        self.assertEqual(p['charge_s'],12600)
        self.assertEqual(p['charge_credit_wh'],0)
        ledger=begin(2,p)
        self.assertEqual(ledger['elapsed_s'],6552)
        self.assertGreater(window_allowance(ledger,1,58,4),0)
        next_ledger=debit(ledger,[{'sid':1},{'sid':1},{'sid':3}],58,4)
        duration=stage_seconds(p,58,4,2)
        self.assertEqual(next_ledger['elapsed_s'],6552+duration)
        self.assertEqual(next_ledger['head_seconds']['17'],6552+duration)
        self.assertEqual(next_ledger['phases'][-1]['head_active_seconds']['17'],0)
        self.assertEqual(next_ledger['phases'][-1]['head_idle_seconds']['17'],duration)
        self.assertAlmostEqual(remaining(ledger,1)-remaining(next_ledger,1),duration)
        with self.assertRaises(ValueError):
            debit(ledger,[{'sid':1}]*300,58,4)
        with self.assertRaises(ValueError):begin(2,engineering(scenario='max',usable_fraction=.6))

    def test_nominal_schedule_explicitly_reports_maximum_failure(self):
        ledger=begin(2,engineering(scenario='nominal'))
        self.assertAlmostEqual(remaining(ledger,1),4785.984)
        ledger=debit(ledger,[{'sid':1}]*100,58,4)
        self.assertTrue(ledger['energy_scenarios']['nominal']['within_model_budget'])
        self.assertFalse(ledger['energy_scenarios']['maximum']['within_model_budget'])

    def test_planning_idle_debits_all_heads_and_stops_at_reserve(self):
        ledger=begin(2,engineering(scenario='max'))
        left=remaining(ledger,1)
        charged=powered_idle(ledger,left+50)
        self.assertAlmostEqual(remaining(charged,3),0)
        self.assertAlmostEqual(charged['phases'][-1]['duration_s'],left)
        self.assertAlmostEqual(charged['phases'][-1]['host_wall_s'],left+50)
        self.assertTrue(charged['energy_scenarios']['maximum']['within_model_budget'])

    def test_power_mask_and_scene_audit_fail_closed(self):
        p=SimpleNamespace(keep_measured=lambda points,heads,margin,estimated_rotations:np.ones(len(points),dtype=bool))
        a=PoweredScene.__new__(PoweredScene);a.provider=p
        a.audit(dict(verified=True,planned_seating=[0]*45,collisions=[],power_seating=[0]*15))
        with self.assertRaises(ValueError):
            a.audit(dict(verified=True,planned_seating=[0]*45,collisions=[],power_seating=[0]*14))
        rotations=np.repeat(np.eye(3)[None],15,axis=0)
        np.testing.assert_array_equal(a.keep_measured(np.zeros((2,3)),np.zeros((15,3)),.01,rotations),[True,True])
        p.keep_measured=lambda *_,**kwargs:[1,1]
        with self.assertRaises(ValueError):a.keep_measured(np.zeros((2,3)),np.zeros((15,3)),.01,rotations)

    def test_published_scene_qualification(self):
        scene=PoweredScene.load()
        self.assertTrue(scene.qualification['verified'])
        self.assertFalse(scene.qualification['physical_ready'])
        self.assertEqual(scene.qualification['head_count'],15)
        alternate=PoweredScene.load('s04')
        self.assertNotEqual(alternate.layout_sha256,scene.layout_sha256)
        self.assertEqual(next(s for s in alternate.placements if s['id']==4)['xyz'],[-4.,27.200000000000003,1.65])
        self.assertEqual(sum(a!=b for a,b in zip(scene.placements,alternate.placements)),1)

    def test_browser_uses_same_fresh_powered_runner(self):
        from .r10_web import Service
        service=Service.__new__(Service)
        service.server=SimpleNamespace(powered_config={'scenario':'nominal','usable_fraction':.8},surveys=2,windows=4,
                                       storage_roots=[Path('E:/FixtureRoot')])
        command,env=service.worker_command('fixture.stl','exclusive-job')
        self.assertIn('rebuild.r11_runner',command)
        self.assertIn('--source',command)
        self.assertNotIn('--base',command)
        self.assertEqual(command[command.index('--windows')+1],'4')
        self.assertEqual(env['CUDA_VISIBLE_DEVICES'],'0')
        self.assertEqual(env['GRAYMATTER_R11_UPLOAD'],'1')
        self.assertEqual(command[command.index('--storage-root')+1],str(Path('E:/FixtureRoot')))

    def test_capacity_report_and_external_alias_rejection(self):
        from .r11_storage import budget,profile,configuration
        from .r10_native_capture import FLOOR,PRIMARY_SPARE
        import uuid
        storage=profile()
        job=Path('C:/GrayMatter-runs')/('r11-budget-check-'+uuid.uuid4().hex)
        result=budget(job,storage,2,4,96,369,100)
        self.assertEqual(result['estimated_retained_base_bytes'],6_600_000_000)
        self.assertEqual(result['base_navigation_bytes'],1_290_000_000)
        self.assertEqual(result['logical_stages'],4)
        self.assertEqual(result['remaining_after_first_allocation'],result['remaining_after_forecast_base']-result['next_allocation_allowance_bytes'])
        self.assertEqual(max(0,result['aggregate_future_budget_bytes']-result['remaining_after_forecast_base']),
                         result['extra_capacity_needed_forecast'])
        self.assertFalse(job.exists())
        with self.assertRaises(ValueError):profile([Path('C:/GrayMatter-runs')])
        exclusive=profile([Path('C:/GrayMatter-runs')],True)
        self.assertEqual(exclusive['storage_roots'],[str(Path('C:/GrayMatter-runs'))])
        self.assertTrue(exclusive['external_only'])
        selected,extra,chosen=configuration(output=Path('C:/GrayMatter-runs'),external_only=True)
        self.assertEqual(selected,Path('C:/GrayMatter-runs'))
        self.assertEqual(extra,[selected]);self.assertEqual(chosen['storage_roots'],[str(selected)])
        with self.assertRaises(ValueError):configuration(primary=Path('D:/GrayMatter-runs'),output=selected)
        with self.assertRaises(ValueError):configuration(output=job)

    def test_logical_stage_uses_four_window_allocation_and_mixed_ray_cost(self):
        from .r11_adaptive import allocation
        from .r08_capture import IDS
        from .r10_native_capture import FLOOR,PRIMARY_SPARE
        # Resource-only fixture; no claims of measured targets or coverage.
        windows=[dict(sid=IDS[i%len(IDS)],window_cells=895**2 if i%2 else 1790**2) for i in range(247)]
        ledger=begin(2,engineering(scenario='nominal'))
        selected=allocation({'windows':windows},ledger,4,None,free_bytes=FLOOR+PRIMARY_SPARE+1_200_000_000)
        self.assertEqual(len(selected['windows']),247)
        self.assertEqual(selected['allocation_windows'],4)
        measured=debit(ledger,selected['windows'],58,4,coarse_heads=selected['per_head_windows'])
        self.assertTrue(measured['energy_scenarios']['nominal']['within_model_budget'])
        self.assertGreater(measured['elapsed_s'],ledger['elapsed_s'])

    def test_mobile_energy_keeps_charge_and_supply_unknown(self):
        from .r11_mobile_energy import audit
        record=audit(6552,142.11,8)
        self.assertFalse(record['physical_dispatch'])
        self.assertFalse(record['auxiliary_supply_qualified'])
        self.assertIsNone(record['charge_s'])
        self.assertIsNone(record['base_output_current_a'])
        self.assertEqual(record['camera_vendor_peak_w'],[100,120])
        self.assertAlmostEqual(record['modeled_powered_elapsed_s'],6694.11)

    @unittest.skipUnless(os.getenv('R11_SMOKE'),'Need recorded powered native detail evidence')
    def test_actual_compressed_adaptive_prefix_seal(self):
        from .r08_capture import digest,save
        from .r08_compact import EVIDENCE,_projection
        from .r10_native_store import Writer,Records
        from .r10_evidence import detail_stage,iter_xyz
        root=Path(os.environ['R11_SMOKE']);receipt=json.loads((root/'receipt.json').read_bytes())
        detail=receipt['detail'];raw=np.fromfile(root/detail['raw'],dtype=EVIDENCE,count=8192)
        xyz=_projection(root,detail)(raw)
        ledger=begin(2,engineering());window=dict(sid=detail['id'],window=detail['window'],window_cells=detail['rays'])
        debited=debit(ledger,[window],58,3246*1790**2/(80555*32446),coarse_heads=[detail['id']])
        with tempfile.TemporaryDirectory(prefix='r11-window-seal-') as folder:
            stage=Path(folder);shutil.copyfile(root/detail['evidence'],stage/detail['evidence'])
            path=stage/'measured.ranges.zlib';writer=Writer(path,lambda *_:None);writer.append(raw);stored=writer.close()
            row=dict(detail,points=len(raw),raw=path.name,xyz_sha256=hashlib.sha256(xyz).hexdigest(),**stored)
            proposed=dict(windows=[window,dict(window,sid=3)])
            save(stage/'proposed-plan.json',proposed)
            proposal_sha=digest(stage/'proposed-plan.json')
            save(stage/'plan.json',dict(windows=[window],executed_prefix_length=1,proposed_plan_sha256=proposal_sha))
            save(stage/'physics-seating.json',dict(verified=True,collisions=[],planned_seating=[{}]*45))
            hashes={p.name:digest(p) for p in stage.iterdir()}
            base=dict(layout='fixture',upload_sha256=receipt['upload_sha256'],build_hashes=receipt['scene_source_hashes'],
                source_run_sha256='fixture-baseline',points=0,spans=[],details=[],acquisition={'fixture_margin_m':.02},
                power_ledger=ledger,hardware_profile='r11-geb271-v1',physical_layout_sha256='fixture-layout')
            save(stage/'result.json',dict(engine='mujoco_warp.rays',grid=[80555,32446],layout=base['layout'],
                source_sha256=base['upload_sha256'],build_hashes=base['build_hashes'],baseline_sha256=base['source_run_sha256'],
                hardware_profile=base['hardware_profile'],physical_layout_sha256=base['physical_layout_sha256'],
                plan_sha256=hashes['plan.json'],proposed_plan_sha256=proposal_sha,campaign_sha256=[],coarse_noise_sequence=1000,
                points=[row],sha256=hashes,measured_fixture_margin_m=.02,coarse_rays=receipt['coarse_rays'],
                coarse_heads=[detail['id']],physical_coarse_s_estimate=58.,physical_detail_per_window_s_lower=3246*1790**2/(80555*32446),
                power_ledger=debited,modeled_added_duration_s=debited['elapsed_s']-ledger['elapsed_s']))
            stage_manifest=detail_stage(base,stage)
            np.testing.assert_array_equal(np.concatenate([p for _,p,_ in iter_xyz(stage_manifest)]),xyz)

    @unittest.skipUnless(os.getenv('R11_SPLIT_TEST') and os.getenv('R11_SMOKE'),'Explicit bounded split-volume fixture')
    def test_actual_split_tile_and_external_seal(self):
        from .r08_capture import digest,save
        from .r08_compact import EVIDENCE,_projection
        from .r10_native_store import Writer,Records
        from .r10_native_capture import Allocator,VOLUMES
        from .r11_storage import profile
        from .r10_evidence import detail_stage,iter_xyz
        root=Path(os.environ['R11_SMOKE']);receipt=json.loads((root/'receipt.json').read_bytes());detail=receipt['detail']
        raw=np.fromfile(root/detail['raw'],dtype=EVIDENCE,count=8192);xyz=_projection(root,detail)(raw)
        with tempfile.TemporaryDirectory(prefix='r11-split-contract-',dir='C:/GrayMatter-runs') as name:
            job=Path(name);allocator=Allocator(job,[p for p in VOLUMES if p.is_dir()],profile())
            stage=job/'detail-000';stage.mkdir()
            try:
                tile=allocator.tile(stage,1_000_000)
                self.assertNotEqual(tile.drive,stage.drive)
                shutil.copyfile(root/detail['evidence'],stage/detail['evidence'])
                path=tile/'measured.ranges.zlib';writer=Writer(path,allocator.guard);writer.append(raw);stored=writer.close()
                row=dict(detail,points=len(raw),raw=path.name,raw_path=str(path.resolve()),xyz_sha256=hashlib.sha256(xyz).hexdigest(),**stored)
                window=dict(sid=row['id'],window=row['window'],window_cells=row['rays'])
                save(stage/'plan.json',dict(windows=[window]));save(stage/'physics-seating.json',dict(verified=True,collisions=[],planned_seating=[{}]*45))
                ledger=begin(2,engineering());cost=3246*1790**2/(80555*32446);debited=debit(ledger,[window],58,cost,coarse_heads=[row['id']])
                hashes={p.name:digest(p) for p in stage.iterdir()}
                base=dict(layout='fixture',upload_sha256=receipt['upload_sha256'],build_hashes=receipt['scene_source_hashes'],
                    source_run_sha256='fixture',points=0,spans=[],details=[],acquisition={'fixture_margin_m':.02},power_ledger=ledger,
                    hardware_profile='r11-geb271-v1',physical_layout_sha256='fixture')
                external={path.name:dict(path=str(path.resolve()),index=stored['record_index'],encoded_sha256=stored['encoded_sha256'],record_index_sha256=stored['record_index_sha256'])}
                result=dict(engine='mujoco_warp.rays',grid=[80555,32446],layout='fixture',source_sha256=base['upload_sha256'],
                    build_hashes=base['build_hashes'],baseline_sha256='fixture',hardware_profile=base['hardware_profile'],physical_layout_sha256='fixture',
                    plan_sha256=hashes['plan.json'],campaign_sha256=[],coarse_noise_sequence=1000,points=[row],sha256=hashes,external_payloads=external,
                    measured_fixture_margin_m=.02,coarse_rays=receipt['coarse_rays'],coarse_heads=[row['id']],physical_coarse_s_estimate=58.,
                    physical_detail_per_window_s_lower=cost,power_ledger=debited,modeled_added_duration_s=debited['elapsed_s']-ledger['elapsed_s'])
                save(stage/'result.json',result);manifest=detail_stage(base,stage)
                np.testing.assert_array_equal(np.concatenate([p for _,p,_ in iter_xyz(manifest)]),xyz)
                print('Verified new split native tile from',stage.drive,'to',tile.drive)
                # At the current reserve, a larger temporary allocation cannot
                # fit D: but may be admitted on F:. No full-size file is written.
                f=Path('F:/GrayMatter-runs')
                if allocator.room().get(f,0)>=100_000_000 and allocator.room().get(Path(tile.drive+'/GrayMatter-runs'),0)<100_000_000:
                    larger=allocator.tile(stage,100_000_000)
                    if larger.drive!=tile.drive and larger.drive!=stage.drive:
                        p=larger/'secondary-test.ranges.zlib';test=Writer(p,allocator.guard);test.append(raw);meta=test.close()
                        with Records(dict(meta,raw_path=str(p),points=len(raw))) as replay:
                            np.testing.assert_array_equal(replay.slice(0,len(raw)),raw)
                        print('Verified alternate authorized tile on',larger.drive)
            finally:
                for volume in allocator.created-{job.parent}:
                    target=(volume/job.name).resolve();self.assertEqual(target.parent,volume.resolve());self.assertTrue(target.name.startswith('r11-split-contract-'))
                    if target.is_dir():shutil.rmtree(target)


if __name__=='__main__':unittest.main()
