"""Small offline checks for the stationary MuJoCo acquisition contract."""
import ast
import io
import inspect
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np
from plyfile import PlyData
import trimesh

from . import engine_registration, hardware
from .engine import PROFILES, profile_settings, run_scan
from .engine_contacts import contacts
from .engine_registration import Observation, estimate, register
from .engine_scene import HANGAR, Rays, measure, model_from_meshes, raster, rig, scene, stl_bytes


def test_piece(x, y, z, extent=.3):
    return trimesh.creation.box([extent]*3).apply_translation([x, y, z])


def verify_run(out):
    """Reconstruct every point from saved rays, with the uploaded STL unavailable."""
    out = Path(out)
    run = json.loads((out / 'run.json').read_text())
    ply = PlyData.read(str(out / 'scan.ply'))
    xyz = np.column_stack([ply['vertex'][k] for k in 'xyz'])
    assert ply.byte_order == '<' and not ply.text and len(xyz) == run['points']
    assert [s['id'] for s in run['stations']] == list(range(1, 10))
    index = 0
    for station in run['stations']:
        with np.load(out / station['evidence'], allow_pickle=False) as z:
            obs = Observation(z['azimuth'], z['elevation'], z['ranges'])
            valid = obs.ranges[np.isfinite(obs.ranges)]
            assert np.all((valid >= .5) & (valid <= 150))
            selected = z['selected'].astype(int)
            assert np.all(np.diff(selected) > 0)
            assert np.all((selected >= 0) & (selected < obs.ranges.size))
            assert station['points'] == len(selected)
            assert station['inverted'] == (station['id'] == 9)
            np.testing.assert_allclose(station['xyz'], z['origin'])
            local = obs.directions(selected) * obs.ranges.ravel()[selected, None]
            measured = local @ z['rotation'].T + z['origin']
            np.testing.assert_allclose(measured, xyz[index:index+len(local)], rtol=0, atol=3e-6)
            index += len(local)
    assert index == len(xyz)


class StationTests(unittest.TestCase):
    def test_no_scene_in_registration(self):
        tree = ast.parse(inspect.getsource(engine_registration))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                self.assertEqual([m.name for m in node.names], ['numpy'])
            if isinstance(node, ast.ImportFrom):
                self.assertIn(node.module, ['dataclasses', 'scipy.spatial.transform'])
            if isinstance(node, ast.Name):
                self.assertNotIn(node.id, ['open', '__import__', 'eval', 'exec'])
            if isinstance(node, ast.Attribute):
                self.assertNotIn(node.attr, ['load', 'fromfile', 'random', 'memmap'])
        with self.assertRaises(ValueError):
            estimate(Observation(np.zeros(1), np.zeros(1), np.full((1, 1), np.nan)))

    def test_hollow_hangar_and_occlusion(self):
        empty = Rays(model_from_meshes({'hangar': stl_bytes(HANGAR)}))
        p, v = np.array([0., 0., 1.]), np.array([[1., 0., 0.]])
        self.assertAlmostEqual(empty.trace(p, v)[0], 40., places=4)
        # Behind the wall, the test piece is invisible. The wall is not
        # the convex hull entry at the origin.
        for x, depth in ((41., 40.), (10., 9.85)):
            model = model_from_meshes({'hangar': stl_bytes(HANGAR),
                                       'part': test_piece(x, 0, 1).export(file_type='stl')})
            self.assertAlmostEqual(Rays(model).trace(p, v)[0], depth, places=4)

    def test_profile_and_limits(self):
        config = hardware.sensor_config()
        for profile in PROFILES:
            vectors, acquisition = profile_settings(config, profile)
            scale = acquisition['stride']
            self.assertEqual(scale > 1, profile in ('preview', 'medium'))
            self.assertAlmostEqual(np.diff(vectors[0])[0], 2*np.pi*scale/acquisition['physical_grid'][0])
            self.assertAlmostEqual(np.diff(vectors[1])[0], 2*np.pi*scale/acquisition['physical_grid'][0])
            if scale == 1:
                self.assertEqual(list(map(len, vectors)), config['profiles'][profile])
        with self.assertRaises(ValueError):
            profile_settings(dict(config, power=dict(config['power'], capacity_wh=.0001)), '1/16')
        grid, settings = profile_settings(config, '1/32')
        self.assertEqual([len(a) for a in grid], [1280, 533])
        self.assertEqual(settings['rays_per_station'], 682240)
        self.assertTrue(np.all((grid[1] >= -np.pi/3) & (grid[1] <= np.pi/2)))
        with self.assertRaises(ValueError):
            profile_settings(config, '1/1')
        setup = (1, np.zeros(3), np.eye(3))
        for x in (.35, 151):
            rays = Rays(model_from_meshes({'piece': test_piece(x, 0, 0).export(file_type='stl')}))
            obs = measure(rays, setup, config, (np.zeros(2), np.zeros(1)), 42)
            self.assertTrue(np.isnan(obs.ranges).all())

    def test_calibration_tolerates_displaced_inverted_sensor(self):
        config = hardware.sensor_config()
        rays = Rays(model_from_meshes({'hangar': stl_bytes(HANGAR)}))
        setup = rig([dict(id=9, xyz=[3.5, -7.2, 23.5], inverted=True)], 144)[0]
        grid = raster(config, '1/32', 4)
        obs = measure(rays, setup, config, grid, 123)
        changed = measure(rays, setup, config, grid, 124)
        self.assertFalse(np.array_equal(obs.ranges, changed.ranges, equal_nan=True))
        blocked = dict(config, noise=dict(config['noise'], assumed_dropout_fraction=1.))
        self.assertTrue(np.isnan(measure(rays, setup, blocked, grid, 123).ranges).all())
        with patch.object(hardware, 'stations', side_effect=AssertionError):
            pose = estimate(obs)
            self.assertLess(np.linalg.norm(pose.origin - setup[1]), .006)
            self.assertLess(np.linalg.norm(pose.rotation - setup[2]), .0004)
            cloud, _ = register(obs, pose, lambda _, d: np.zeros(len(d)))
            self.assertEqual(len(cloud), 0)
            # Registration still works after serialization, without the rig,
            # source mesh, noise generator or a lookup of nominal sensor poses.
            raw = io.BytesIO()
            np.savez(raw, azimuth=obs.azimuth, elevation=obs.elevation, ranges=obs.ranges)
            raw.seek(0)
            with np.load(raw, allow_pickle=False) as restored:
                isolated = Observation(**restored)
            with patch('builtins.open', side_effect=AssertionError), \
                 patch('numpy.random.default_rng', side_effect=AssertionError):
                replay = estimate(isolated)
                replay_cloud, _ = register(isolated, replay, lambda _, d: np.zeros(len(d)))
            np.testing.assert_array_equal(cloud, replay_cloud)
            np.testing.assert_allclose(pose.origin, replay.origin)
            np.testing.assert_allclose(pose.rotation, replay.rotation)

    def test_collision_halts_ascii_upload(self):
        with TemporaryDirectory() as temp:
            src = Path(temp) / 'touch.stl'
            src.write_text(test_piece(39.3, 0, 1.178, .20).export(file_type='stl_ascii'))
            with self.assertRaisesRegex(ValueError, 'collision'):
                run_scan(src, temp)
            report = json.loads((Path(temp)/'run.json').read_text())
            self.assertTrue(any(e['parts'][0] == 'object' and e['parts'][1].startswith('S01')
                                for e in report['collisions']))
            self.assertFalse((Path(temp)/'scan.ply').exists())

    def test_hangar_contact_and_containment(self):
        with TemporaryDirectory() as temp:
            src = Path(temp) / 'part.stl'
            src.write_bytes(test_piece(0., 0., 1., 1.).export(file_type='stl'))
            layout = [(1, [39.99, 0., 1.], np.eye(3)), (2, [0., 0., 1.], np.eye(3))]
            events = contacts(scene(src, layout, hardware))
            self.assertEqual({e['parts'][0] for e in events}, {'object', 'hangar'})

    def test_recover_ply_from_evidence(self):
        with TemporaryDirectory() as temp:
            src = HANGAR.parents[1] / 'challenges/die/die.stl'
            result = run_scan(src, temp)
            self.assertGreater(result['points'], 0)
            self.assertEqual(result['collisions'], [])
            verify_run(temp)


if __name__ == '__main__':
    unittest.main()
