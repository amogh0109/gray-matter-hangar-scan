"""Run with .venv-analysis Python after mobile_plan.py. No reference geometry."""

import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

import mobile_plan as mp


class PlanTests(unittest.TestCase):
    def test_only_nine_streams(self):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            names = ['fixed/1', 'fixed/2', 'fixed/3', 'fixed/4', 'raised/5',
                     'raised/6', 'raised/7', 'raised/8', 'roof/9']
            for i, name in enumerate(names, 1):
                path = base / (name + '.bin')
                path.parent.mkdir(exist_ok=True)
                np.array([i, 1., .4], dtype='<f4').tofile(path)
            pts, ids, sources = mp.read_observations(base)
            np.testing.assert_array_equal(pts[:, 0], np.arange(1, 10))
            np.testing.assert_array_equal(pts[:, 0], ids)
            self.assertEqual([s['file'] for s in sources], [n + '.bin' for n in names])
            path.write_bytes(b'bad')
            with self.assertRaises(ValueError):
                mp.read_observations(base)

    def test_no_evidence_and_blocked_start(self):
        with self.assertRaisesRegex(ValueError, 'No measured'):
            mp.route(np.empty((0, 3)), np.empty(0))
        with self.assertRaisesRegex(ValueError, 'launch'):
            mp.route(np.array([[*mp.START, .1]]), np.array([1]))

    def test_saved_proposal(self):
        result = json.loads(mp.OUTPUT.read_text())
        pts, ids, sources = mp.read_observations(mp.INPUT)
        self.assertEqual(result['sources'], sources)
        self.assertFalse(result['executionAllowed'])
        self.assertEqual(result['newMobileReturns'], 0)
        self.assertIsNone(result['coverageGain'])
        xy = np.array(result['path'])
        self.assertTrue(np.all(np.abs(xy) <= mp.LIMIT))
        steps = np.linalg.norm(np.diff(xy, axis=0), axis=1)
        self.assertAlmostEqual(steps.sum(), result['lengthM'], delta=1e-5)
        self.assertLessEqual(steps.sum(), mp.MAX_DISTANCE)
        self.assertLessEqual(steps.max(), np.sqrt(2)*mp.CELL + 1e-8)
        continuous_bound = cKDTree(pts[:, :2]).query(xy)[0].min() - steps.max()/2
        self.assertGreaterEqual(continuous_bound, mp.BUFFER)
        self.assertAlmostEqual(continuous_bound, result['measuredXYGapLowerBoundM'])
        parts = json.loads((mp.ARM.parent / 'parts.json').read_text())['arm'][2:]
        self.assertEqual(len(parts), 6)
        stops = result['stops']
        self.assertTrue(0 < len(stops) <= mp.MAX_STOPS)
        last = 0
        for stop in stops:
            index = stop['index']
            self.assertTrue(last < index < len(xy))
            last = index
            aim = np.array(stop['aim'])
            self.assertTrue(np.any(np.all(pts == aim, axis=1)))
            same = np.all(np.floor(pts / mp.VOXEL) == np.floor(aim / mp.VOXEL), axis=1)
            self.assertEqual(np.unique(ids[same]).tolist(), stop['observedBy'])
            self.assertEqual(int(same.sum()), stop['voxelReturns'])
            self.assertLessEqual(len(stop['observedBy']), 2)
            # Rebuild FK independently using the converted robot description.
            r = Rotation.from_euler('z', stop['yaw'])
            pos = np.r_[xy[index], 0.] + r.apply(mp.MOUNT)
            for part, angle in zip(parts, stop['jointsRad'], strict=True):
                low, high = part['limits']
                self.assertTrue(low <= angle <= high)
                pos += r.apply(part['xyz'])
                r = r * Rotation.from_euler('xyz', part['rpy']) * Rotation.from_euler('z', angle)
            cam = pos + r.apply([0, 0, mp.CAMERA_OFFSET])
            np.testing.assert_allclose(cam, stop['camera'], atol=1e-8)
            depth = np.linalg.norm(aim - cam)
            self.assertTrue(.20 <= depth <= .60)
            self.assertLess(np.linalg.norm(cam + r.apply([0, 0, depth]) - aim), .002)
        self.assertEqual(last, len(xy)-1)


if __name__ == '__main__':
    unittest.main()
