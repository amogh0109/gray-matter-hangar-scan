"""Fast local checks for an actual off-screen render, independent of mobile planning."""
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import mujoco as mj
import numpy as np
import pygame
import trimesh

from .mobile_physics import scene
from .mobile_scan_sensor import Exposure
from .robot_camera import RobotCamera


class CameraTests(unittest.TestCase):
    def test_on_worker(self):
        with ThreadPoolExecutor(max_workers=1) as pool:
            pool.submit(self._capture).result()

    def _capture(self):
        with TemporaryDirectory() as tmp:
            base = Path(tmp)
            # Just a test object. Robot, camera and building use the production rig.
            part = base / "test.stl"
            trimesh.creation.icosphere(radius=.19).apply_translation([1.9, .02, .37762]).export(part)
            model, data = scene(part, [0., 0.], 0., fixtures=False)
            folder = base / "camera"
            cam = RobotCamera(model, data, base)
            try:
                rgba, qpos = model.geom_rgba.copy(), data.qpos.copy()
                self.assertIsNone(cam.capture(0))
                first = (folder / "latest.jpg").read_bytes()
                self.assertEqual(first[:2], b"\xff\xd8")
                frame = pygame.image.load(folder / "latest.jpg")
                self.assertEqual(frame.get_size(), (cam.width, cam.height))
                self.assertGreater(frame.get_at((cam.width//2,cam.height//2)).r,
                                   frame.get_at((60,cam.height//2)).r + 25)
                self.assertFalse((folder / "index.json").exists())
                self.assertEqual(json.loads((folder / "latest.json").read_text())["frame"], 0)
                np.testing.assert_array_equal(model.geom_rgba, rgba)
                np.testing.assert_array_equal(data.qpos, qpos)
                gl = cam._renderer.scene.camera[0]
                exposure = Exposure(model, data)
                seen = []
                def observe(origin, vectors):
                    seen.append((origin, vectors))
                    return np.full(len(vectors), -1.)
                exposure._distances = observe
                # Use the four central depth pixel rays to check the true axis.
                exposure.read(np.array([v*1280+u for v in (359,360) for u in (639,640)]))
                eye, rays = seen[0]
                np.testing.assert_allclose(gl.pos, eye, atol=1e-6)
                np.testing.assert_allclose(gl.forward, rays.mean(axis=0), atol=1e-6)
                np.testing.assert_allclose(gl.up, [0., 0., 1.], atol=.01)
                aspect = cam.width / cam.height
                half = gl.frustum_top / gl.frustum_near
                self.assertAlmostEqual(math.degrees(2*math.atan(half*aspect)), 87, delta=.05)
                self.assertAlmostEqual(math.degrees(2*math.atan(half)), 58, delta=.01)
                cam.capture(.1)
                self.assertEqual(len(cam.frames), 1)
                data.joint("mobile_yaw").qpos[0] = math.pi / 2
                mj.mj_forward(model, data)
                cam.capture(.1, force=True)
                cam.capture(.1, force=True)
                self.assertNotEqual(first, (folder / "latest.jpg").read_bytes())
                np.testing.assert_allclose(gl.pos, [-eye[1], eye[0], eye[2]], atol=1e-6)
                direction = rays.mean(axis=0)
                np.testing.assert_allclose(gl.forward, [-direction[1], direction[0], direction[2]], atol=1e-6)
                with self.assertRaises(ValueError):
                    cam.capture(.05)
                cam.capture(.3)
            finally:
                cam.close()
            cam.close()
            index = json.loads((folder / "index.json").read_text())
            self.assertEqual([r["t"] for r in index["frames"]], [0., .1, .3])
            for r in index["frames"]:
                self.assertEqual(set(r), {"file","t"})
                self.assertTrue((folder / r["file"]).is_file())
            self.assertFalse(list(folder.glob("*.part")))
            self.assertEqual((folder / index["frames"][-1]["file"]).read_bytes(),
                             (folder / "latest.jpg").read_bytes())
            with self.assertRaises(FileExistsError):
                RobotCamera(model, data, base)
