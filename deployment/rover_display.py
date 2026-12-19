"""Read recorded rover poses and wrist measurements for the judge dashboard."""
from functools import lru_cache
import json
from pathlib import Path
import threading

import numpy as np


def load(path):
    try:
        return json.loads(path.read_bytes())
    except (OSError, ValueError):
        return None


@lru_cache(maxsize=8)
def sealed_tail(path, modified):
    record = load(path)
    return record.get("trace", [])[-32:] if record else []


class RoverDisplay:
    def __init__(self):
        self.lock = threading.Lock()
        self.model = None

    def geometry(self):
        with self.lock:
            self.prepare()
            return self.packet

    def prepare(self):
        if self.model is not None:
            return
        from rebuild.r08_mount import attach
        from rebuild.r08_robot import build
        from rebuild.r08_web import packet

        self.model, self.data = build(tool=attach, driven=True)
        m = self.model
        self.ids = np.flatnonzero(m.geom_group == 3)
        meta, parts = [], []
        for k in self.ids:
            mid = m.geom_dataid[k]
            a, b = m.mesh_vertadr[mid], m.mesh_faceadr[mid]
            xyz = m.mesh_vert[a:a + m.mesh_vertnum[mid]][m.mesh_face[b:b + m.mesh_facenum[mid]]].reshape(-1, 3)
            meta.append([m.geom(int(k)).name, np.rint(m.geom_rgba[k, :3] * 255).astype(int).tolist(), len(xyz)])
            parts.append(xyz.astype("<f4").tobytes())
        self.packet = packet(meta, parts)

    def poses(self, motion):
        path = motion / "motion.json"
        try:
            rows = sealed_tail(path, path.stat().st_mtime_ns)
            source = "sealed replay"
        except OSError:
            rows = load(motion / "display-trace.json") or []
            source = "live motion telemetry"
        if not rows:
            return source, []
        import mujoco as mj
        with self.lock:
            self.prepare()
            d, m = self.data, self.model
            sensor = m.site("mr130_optical").id
            result = []
            for row in rows[-16:]:
                q = np.asarray([*row["xy"], row["yaw"], *row["wheels"], *row["q"]], float)
                if q.shape != (13,) or not np.isfinite(q).all():
                    continue
                d.qpos[:] = q
                mj.mj_forward(m, d)
                transforms = np.empty((len(self.ids), 3, 4), dtype="<f4")
                transforms[:, :, :3] = d.geom_xmat[self.ids].reshape(-1, 3, 3)
                transforms[:, :, 3] = d.geom_xpos[self.ids]
                optical = np.eye(4)
                optical[:3, :3] = d.site_xmat[sensor].reshape(3, 3)
                optical[:3, 3] = d.site_xpos[sensor]
                result.append({"t": row["time"], "xy": row["xy"], "mode": row["mode"],
                               "matrices": transforms.reshape(-1, 12).tolist(), "optical": optical.tolist()})
        return source, result

    @staticmethod
    def frames(motion):
        frames = []
        for path in sorted((motion / "mr130").glob("[0-9][0-9][0-9][0-9][0-9].json")):
            record = load(path)
            if not record or record.get("depth") != path.stem + ".z.npy":
                continue
            accepted = bool(record["accepted"])
            matrix = record["estimated_world_T_camera"] if accepted else record["prior"]
            frames.append({"id": int(path.stem), "t": record["t"], "accepted": accepted,
                           "points": record["points"], "optical": matrix, "reason": record.get("reason", "")})
        return frames

    @staticmethod
    @lru_cache(maxsize=128)
    def sample(motion, index):
        from rebuild.r09_store import measured
        from rebuild.r08_sensor import recover

        record = load(motion / "mr130" / f"{index:05d}.json")
        if record is None:
            return None
        if not record["accepted"] or not record["points"]:
            return b""
        depth, ids = measured(motion, index, record)
        picks = ids[np.linspace(0, len(ids) - 1, min(2500, len(ids)), dtype=int)]
        points = recover(picks, depth, np.asarray(record["estimated_world_T_camera"]))
        return np.ascontiguousarray(points, dtype="<f4").tobytes()
