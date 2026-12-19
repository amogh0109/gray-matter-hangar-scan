"""Display-only MuJoCo view through the selected RB-KAIROS depth optical frame."""
import io
import json
import math
import os
from pathlib import Path
import time

import mujoco as mj
import numpy as np
import pygame
from scipy.spatial.transform import Rotation

from .mobile_rig import BASE, CAMERA, RADIUS
from .mobile_profiles import REFERENCE, SAFETY
from .mobile_scan_sensor import Exposure, from_report


def _publish(path, payload):
    """Replace one complete artifact. Windows HTTP readers can briefly hold the file."""
    temp = path.with_suffix(path.suffix + ".part")
    try:
        temp.write_bytes(payload)
        for attempt in range(7):
            try:
                os.replace(temp, path)
                return
            except PermissionError:
                if attempt == 6:
                    raise
                time.sleep(.002 * 2**attempt)
    finally:
        temp.unlink(missing_ok=True)


def _json(path, value):
    _publish(path, json.dumps(value, allow_nan=False, separators=(",", ":")).encode())


class RobotCamera:
    """Own on the physics thread. Capture after mj_forward, close in finally."""
    period = .2
    height = 360

    def __init__(self, model, data, out_dir):
        self.folder = Path(out_dir) / "camera"
        self.folder.mkdir(parents=True, exist_ok=True)
        if any(self.folder.iterdir()):
            raise FileExistsError(f"Camera directory must be fresh: {self.folder}")
        self.frames = []
        self._data = data
        self._body = data.body(BASE)
        # Same deterministic factory as MobileScanner. Never read pixels or
        # advance the sensor's measurement RNG to make a display frame.
        run = Path(out_dir) / "run.json"
        default = SAFETY if mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, "mobile_rgbd_nir") >= 0 else REFERENCE
        self.profile = json.loads(run.read_text(encoding="utf8")).get("mobile_profile", default) if run.is_file() else default
        sensor = from_report({"mobile_profile": self.profile}, replay=True)
        self.variant = sensor["variant"]
        mount = Exposure(model, data, sensor=sensor)
        self._offset = np.array(CAMERA) - [0, 0, RADIUS] + mount.mount_error
        self._axes = Rotation.from_rotvec([0., mount.pitch_error, mount.yaw_error]).as_matrix()
        self._fov = sensor["fov_deg"]
        half_x, half_y = np.tan(np.radians(self._fov) / 2)
        # MuJoCo derives horizontal field from vertical field and viewport aspect.
        self.width = 2 * round(self.height * half_x / half_y / 2)
        self._top = .035 * half_y
        self._options = mj.MjvOption()
        # Hide the host housing and contact helpers, never the measured scene.
        self._options.geomgroup[:] = [1, 0, 0, 0, 0, 0]
        self._object = model.geom("object").id
        self._hangar = model.geom("hangar").id
        self._renderer = mj.Renderer(model, height=self.height, width=self.width)
        self._next = 0.

    def _render(self):
        renderer = self._renderer
        renderer.update_scene(self._data, scene_option=self._options)
        scene = renderer.scene
        # This optical transform is private to rendering. Never serialize it.
        rotation = self._body.xmat.reshape(3, 3)
        eye = self._body.xpos + rotation @ self._offset
        axes = rotation @ self._axes
        forward, up = axes[:, 0], axes[:, 2]
        for cam in scene.camera:
            cam.pos[:] = eye
            cam.forward[:] = forward
            cam.up[:] = up
            cam.frustum_center = 0.
            cam.frustum_near, cam.frustum_far = .035, 160.
            cam.frustum_top, cam.frustum_bottom = self._top, -self._top
        # The hangar is viewed from inside. Draw both sides of uploaded triangles.
        for flag in (mj.mjtRndFlag.mjRND_CULL_FACE, mj.mjtRndFlag.mjRND_FOG,
                     mj.mjtRndFlag.mjRND_SHADOW, mj.mjtRndFlag.mjRND_REFLECTION):
            scene.flags[flag] = 0
        for geom in scene.geoms[:scene.ngeom]:
            if geom.objtype == mj.mjtObj.mjOBJ_GEOM:
                if geom.objid == self._object:
                    geom.rgba[:] = [.86, .9, .93, 1.]
                elif geom.objid == self._hangar:
                    geom.rgba[:] = [.37, .46, .54, 1.]
                geom.specular = .1
        light = scene.lights[0]
        light.pos[:] = eye
        light.dir[:] = [.36, -.42, -.83]
        light.ambient[:] = [.55, .58, .62]
        light.diffuse[:] = [.61, .59, .55]
        light.specular[:] = [.18, .18, .18]
        pixels = renderer.render()
        jpeg = io.BytesIO()
        surface = pygame.image.frombuffer(pixels, (self.width, self.height), "RGB")
        pygame.image.save(surface, jpeg, "camera.jpg")
        return jpeg.getvalue()

    def capture(self, t, force=False):
        """Sample by simulation time and immediately publish a new frame when due."""
        t = round(float(t), 8)
        if self._renderer is None:
            raise RuntimeError("Camera is closed")
        if not math.isfinite(t) or t < 0 or self.frames and t < self.frames[-1]["t"]:
            raise ValueError("Camera requires monotonic simulation time in seconds")
        if self.frames and (t == self.frames[-1]["t"] or not force and t < self._next - 1e-7):
            return
        n = len(self.frames)
        image = self._render()
        name = f"frame-{n:05d}-{round(t*1000000):012d}us.jpg"
        _publish(self.folder / name, image)
        _publish(self.folder / "latest.jpg", image)
        _json(self.folder / "latest.json", {"t": t, "frame": n, "file": name})
        self.frames.append({"t": t, "file": name})
        self._next = t + self.period

    def close(self):
        if self._renderer is None:
            return
        try:
            _json(self.folder / "index.json", {
                "frames": self.frames, "width": self.width, "height": self.height,
                "fov_deg": self._fov, "period_s": self.period,
                "mobile_profile": self.profile, "variant": self.variant,
                "source": f"MuJoCo display only, {self.variant} depth optical frame, simulated materials",
            })
        finally:
            self._renderer.close()
            self._renderer = None
