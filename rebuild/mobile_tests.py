"""Run with .venv-rebuild/Scripts/python.exe -B -m unittest rebuild.mobile_tests."""
import hashlib
import os
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import mujoco as mj
import numpy as np

from . import mobile, mobile_physics as physics
from .mobile_clearance import Corridor, StaticSupport, checked_ids, launch_alignment
from .mobile_gaps import _features
from .mobile_rig import ASSETS, CONFIG, odometry, wheel_rates

DIE = Path(__file__).resolve().parents[1]/'public/challenges/die/die.stl'


class MobileTests(unittest.TestCase):
    def test_dense_fixture_and_station_mask(self):
        ids=[*range(1,10),*range(11,18)]
        self.assertEqual(checked_ids(ids),ids)
        for invalid in (ids+[18], [1,10], [1,1], [0], [21]):
            with self.assertRaises(ValueError):
                checked_ids(invalid)
        # Bit arithmetic unit test only. These are not sensor inputs.
        masks=np.array([511,1<<16,sum(1<<(x-1) for x in ids)],np.uint32)
        views=_features(np.ones(3),masks,np.zeros(3),.2)[0]
        np.testing.assert_array_equal(views,[9,1,16])
        m,_=physics.scene(DIE,(-36.,0.),0.,layout='trial-dense16',expected_ids=ids)
        names=[m.geom(i).name for i in range(m.ngeom)]
        self.assertEqual([n for n in names if n.startswith('S') and n.endswith('_base')],
                         [f'S{i:02}_base' for i in ids])
        with self.assertRaisesRegex(ValueError,'fixture IDs'):
            physics.scene(DIE,(-36.,0.),0.,layout='raised-nine',expected_ids=ids)

    def test_execution_bound(self):
        self.assertGreater(physics.MAX_SECONDS,300.)
        self.assertEqual(physics.MAX_SECONDS,CONFIG['power']['runtime_upper_s'])
        self.assertGreater(physics.STALL_S,np.pi/physics.TURN)
        with self.assertRaisesRegex(ValueError,'Bounded motion'):
            physics.check_route(DIE,None,{},limit_s=physics.MAX_SECONDS+1)

    def test_p40_seam_and_physical_identity(self):
        from . import p40_trial
        from .mobile_clearance import _nearest_azimuth
        _,(az,el),_=p40_trial.settings()
        a=az[8::16]
        seam=2*np.pi+a[0]-a[-1]
        self.assertLess(seam,a[1]-a[0])
        np.testing.assert_array_equal(_nearest_azimuth(a,a[-1]+seam*np.array([.1,.9])),
                                      [len(a)-1,0])
        self.assertEqual(divmod(int(np.uint32(len(az)*len(el)-1)),len(el)),(80554,32445))
        m,_=physics.scene(DIE,(-36.,0.),0.,layout='trial-p40',instrument=p40_trial.MODEL)
        parts=[m.geom(i) for i in range(m.ngeom) if m.geom(i).name.startswith('S')]
        self.assertEqual(len(parts),128)
        self.assertTrue(all(int(g.group[0])==0 and m.mesh(g.dataid[0]).name.startswith('p40_')
                            for g in parts))
        with self.assertRaisesRegex(ValueError,'scanner model disagrees'):
            physics.scene(DIE,(-36.,0.),0.,layout='trial-dense16',instrument=p40_trial.MODEL)

    def test_gst_seats_lidar_and_mobile_collision(self):
        from .p40_trial import MODEL
        from research.industrial.p40_gst_checks import inspect_seating
        from .mobile_rig import BASE,CAMERA,RADIUS
        for name in physics.GST_LAYOUTS:
            audit={}
            m,d=physics.scene(DIE,(-36.,0.),0.,layout=name,instrument=MODEL,support_audit=audit)
            self.assertTrue(audit['verified'])
            self.assertEqual(len(audit['planned_seating']),48)
            self.assertFalse(audit['collisions'])
            self.assertEqual(m.ngeom,435)
            self.assertEqual(d.ncon,0)
            self.assertEqual(sum(x['deck_z_m']==6. for x in audit['planned_seating']),
                             12 if name.endswith('-multi') else 0)
            # Physical fault injection only. Coordinates do not reach planning.
            center=d.body('S03').xpos.copy()
            d.qpos[:3]=[center[0]+1.5+36.,center[1],np.pi]
            mj.mj_forward(m,d)
            self.assertEqual(physics._contacts(m,d),([],[]))
            eye=d.body(BASE).xpos+d.body(BASE).xmat.reshape(3,3)@(np.array(CAMERA)-[0,0,RADIUS])
            for origin in (center*[1,1,0]+[1.,0.,.3083],eye):
                ids=np.empty(1,np.int32)
                direction=np.array([-1.,(center[1]-origin[1])/.77,0.])
                direction/=np.linalg.norm(direction)
                dist=mj.mj_ray(m,d,origin,direction,physics.MASK,True,-1,ids)
                self.assertTrue(.30<dist<1.)
                self.assertIn('GST120',m.geom(ids[0]).name)
            d.qpos[:3]=[center[0]+.65+36.,center[1],0.]
            mj.mj_forward(m,d)
            report={}
            physics.drive(m,d,[],[],[-36.,0.,0.],report)
            self.assertEqual(report['status'],'Collision stop')
            self.assertTrue(any('GST120' in x['parts'][1] for x in report['collisions']))
            self.assertTrue(report['hull_stops'])
            # Even a pad with no triangle contact must be positively seated.
            m.geom('S03_GST4_pad0').pos[2]+=.003
            fault=inspect_seating(m,[])
            self.assertFalse(fault['verified'])
            self.assertEqual(fault['collisions'][0]['parts'],['hangar','S03_GST4_pad0'])

    def test_overhang_and_sightline_are_separate(self):
        from .mobile_gaps import overhang_veto
        from .mobile_explore import MeasuredMap
        from .mobile_rig import CAMERA
        from scipy.spatial import cKDTree
        # Predicate unit inputs only. No generated records enter any survey.
        grid=overhang_veto(np.array([[0.,0.,1.05],[2.,0.,1.90]]))
        self.assertTrue(grid[200,180])
        self.assertFalse(grid[210,180])
        self.assertFalse(overhang_veto(np.empty((0,3))).any())
        state=MeasuredMap.__new__(MeasuredMap)
        aim=np.array([2.,0.,CAMERA[2]])
        state.landmark_xyz=cKDTree([aim])
        self.assertEqual(state.sight_obstructions(np.zeros((1,2)),aim)[0],0)
        state.landmark_xyz=cKDTree([[1.,0.,CAMERA[2]]])
        self.assertGreaterEqual(state.sight_obstructions(np.zeros((1,2)),aim)[0],2)

    def test_sources(self):
        for entry in json.loads((ASSETS/'sources.json').read_text()):
            self.assertEqual(hashlib.sha256((ASSETS/entry['filename']).read_bytes()).hexdigest(),
                             entry['sha256'])

    def test_kinematics_and_limits(self):
        for v in ((.2,0.,0.),(0.,-.1,0.),(.1,.2,.15)):
            np.testing.assert_allclose(odometry(wheel_rates(*v)),v,atol=1e-10)
        self.assertLess(physics.SPEED, CONFIG['speed_max_m_s'])
        for name,pos,rays,bounds in physics.GRIDS:
            np.testing.assert_allclose(np.linalg.norm(rays,axis=1),1)
            self.assertGreater(bounds[0],0.)
            self.assertTrue(name.startswith('S300'))
            self.assertEqual(rays.shape,(541,3))
            self.assertTrue(np.all(rays[:,2]==0))
            self.assertAlmostEqual(np.rad2deg(np.ptp(np.unwrap(np.arctan2(rays[:,1],rays[:,0])))),270.)

    def test_no_incomplete_stream_or_unobserved_alignment(self):
        with TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(ValueError,'Incomplete'):
                StaticSupport().save(tmp)
        initial=np.array([-36.,0.,0.])
        q,diagnostic=launch_alignment(initial,np.empty((0,3)))
        np.testing.assert_array_equal(initial,q)
        self.assertFalse(diagnostic['applied'])

    def test_bounded_measured_sweep(self):
        m,d=physics.scene(DIE,(-36.,.02),.004,fixtures=False)
        hits,counts,bundles=physics.observe(m,d,np.random.default_rng(811))
        self.assertEqual(len(bundles),2)
        self.assertGreater(len(hits),60)
        self.assertTrue(all(0<=n<=481 for n in counts.values()))
        _,fit=launch_alignment([-36.,0.,0.],hits)
        self.assertEqual(fit['wall_axis'],'x')
        self.assertEqual(fit['wall_m'],-40.)

    def test_planner_rejects_mesh(self):
        with TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(ValueError,'Measured PLY'):
                mobile.plan(DIE,tmp)
            self.assertFalse((Path(tmp)/'mobile.json').exists())

    def test_no_hit_or_short_hit_never_extends(self):
        # Unit inputs exercise the evidence predicate only. Never used as run data.
        samples=np.array([[1.,0.,.1],[1.,0.,.3],[1.,0.,.5],[1.,0.,.7]])
        c=Corridor(samples,np.array([True,False,True,True]),np.array([[0]]))
        laser=np.array([0.,0.,.3])
        for i,x in enumerate([None,.8,.8,1.3,1.3]):
            hits=np.empty((0,3)) if x is None else np.array([[x,0.,.3]])
            c.update(np.zeros(3),np.eye(2),[(laser,hits)],.1*i)
            self.assertEqual(c.limit,int(i==4))

    def test_contacts(self):
        # Fault injection in the physics scene, independent of all route planning.
        m,d=physics.scene(DIE,(0.,0.),0.,fixtures=False)
        self.assertAlmostEqual(m.body_mass.sum(),115.)
        self.assertEqual(m.nu,7)
        self.assertTrue(np.all(m.geom_type[m.geom_group==3]==mj.mjtGeom.mjGEOM_MESH))
        for xy,name in (((39.8,0),'hangar_wall_0'),((36,29),'hangar_stairs'),((8,-7),'object')):
            mj.mj_resetData(m,d)
            d.qpos[:2]=xy
            mj.mj_forward(m,d)
            report={}
            physics.drive(m,d,[xy,xy],[],[*xy,0.],report)
            self.assertEqual(report['status'],'Collision stop')
            self.assertEqual(report['duration_s'],0.)
            self.assertTrue(any(e['parts'][1]==name for e in report['collisions']))

    @unittest.skipUnless(os.environ.get('GMR_TEST_NATIVE_DIE')=='1',
                         'Explicit full native end-to-end test only')
    def test_live(self):
        from .engine import run_scan
        with TemporaryDirectory() as tmp,TemporaryDirectory() as blank:
            out=Path(tmp)
            run_scan(DIE,out,profile='1/1')
            scan=out/'scan.ply'
            with scan.open('rb') as stream:
                fingerprint=hashlib.file_digest(stream,'sha256').digest()
            proposal=mobile.plan(scan,blank)
            self.assertTrue(proposal['stops'])
            self.assertFalse(proposal['executed'])
            hold=mobile.execute(DIE,blank)
            self.assertIn('Hold',hold['status'])
            self.assertFalse(hold['executed'])
            self.assertEqual(mobile.plan(scan,out),proposal)
            r=mobile.execute(DIE,out)
            with scan.open('rb') as stream:
                self.assertEqual(fingerprint,hashlib.file_digest(stream,'sha256').digest())
            fusion=json.loads((out/'fusion.json').read_text())
            self.assertEqual(r['points'],fusion['mobile_points'])
            self.assertEqual(fusion['merged_points'],fusion['fixed_points']+r['points'])
            self.assertTrue(json.loads((out/'camera/index.json').read_text())['frames'])
            self.assertEqual(json.loads((out/'live.json').read_text())['status'],r['status'])
            self.assertTrue(r['replans'])
            self.assertTrue(r['exploration_views'])
            self.assertTrue(fusion['frames'])
            self.assertTrue(all(f['forced'] and f['rays']==921600 and f['stride']==1 for f in fusion['frames']))
            self.assertEqual(r['collisions'],[])
            self.assertGreater(r['executed_distance_m'],0.)
            self.assertNotEqual(r['trajectory'][0]['estimated'][:2],r['executed'][0])
            self.assertTrue(all(len(p['wheels'])==4 for p in r['trajectory']))
            self.assertTrue(all(n>0 for n in r['sensing']['valid'].values()))
            self.assertEqual(r['trajectory'][-1]['time'],r['duration_s'])


if __name__=='__main__':
    unittest.main()
