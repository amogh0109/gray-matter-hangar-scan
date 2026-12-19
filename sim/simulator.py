"""Physics side and post-hoc diagnostics. Never pass this state to the planner."""

import numpy as np
from embreex.mesh_construction import TriangleMesh
from embreex.rtcore_scene import EmbreeScene

from pipeline import ANGLES, RANGE, START, beams


def load_stl(path):
    """Read untransformed binary STL triangles in metres."""
    with path.open('rb') as f:
        f.seek(80)
        count = int.from_bytes(f.read(4), 'little')
        if not count or path.stat().st_size != 84 + count * 50:
            raise ValueError(f'Expected a complete binary STL: {path}')
        data = np.fromfile(f, dtype='<3f4,(3,3)<f4,<u2', count=count)
    triangles = data['f1'].copy()
    if not np.isfinite(triangles).all():
        raise ValueError(f'Nonfinite geometry: {path}')
    return triangles


class Scene:
    def __init__(self, *meshes):
        self.bvh = EmbreeScene()
        self.models = [TriangleMesh(self.bvh, triangles) for triangles in meshes]

    def distance(self, origins, directions):
        return self.bvh.run(origins, directions, query='DISTANCE')

    def scan(self, poses, mount, rng):
        # Small pointing jitter is unknown to registration.
        angles = ANGLES + rng.normal(0, np.deg2rad(0.02), (len(poses), len(ANGLES)))
        origins, directions = beams(poses, mount, angles)
        hit = self.bvh.run(origins, directions, output=1)
        depth = hit['tfar']
        valid = (hit['geomID'] >= 0) & (depth >= RANGE[0]) & (depth <= RANGE[1])
        normals = hit['Ng']
        cosine = np.abs(np.sum(normals * directions, axis=1))
        cosine /= np.maximum(np.linalg.norm(normals, axis=1), 1e-12)
        # More dropouts at glancing incidence and at long range.
        dropout = 0.01 + 0.07 * (np.minimum(depth, 30)/30)**2 + 0.25 * (1 - cosine)**6
        ok = valid & (rng.random(len(depth)) >= dropout)
        ranges = np.full(len(depth), np.nan, dtype=np.float32)
        noise = rng.normal(0.005, np.where(depth[ok] <= 10, 0.010, 0.030))
        ranges[ok] = np.round(depth[ok] + noise, 3)
        ranges[(ranges < RANGE[0]) | (ranges > RANGE[1])] = np.nan
        return ranges, Audit(origins, directions, depth, hit['geomID'], valid)


def drive(ds, turns, rng):
    """Execute nominal increments with tracking errors. Simulate odometry sensors."""
    # True launch differs slightly from the surveyed prior.
    x, y, yaw = START + rng.normal(0, [0.008, 0.008, np.deg2rad(0.02)])
    travel = ds * (1 + rng.normal(0, 0.002, len(ds)))
    turn = turns + rng.normal(0, np.deg2rad(0.002), len(ds))
    heading = yaw + np.r_[0, np.cumsum(turn)]
    # Arc integration of the differential drive, including straight-line limit.
    chord = travel * np.sinc(turn / (2 * np.pi))
    delta = chord * np.exp(1j * (heading[:-1] + turn / 2))
    xy = complex(x, y) + np.r_[0, np.cumsum(delta)]
    truth = np.column_stack((xy.real, xy.imag, heading))
    encoder = travel * 1.0005 + rng.normal(0, 0.00025, len(travel))
    gyro = turn + np.deg2rad(rng.normal(0.000015, 0.002, len(turn)))
    return truth, encoder, gyro


def clearance(truth, triangles):
    """Conservative swept-volume lower bound for this route, ignoring the floor."""
    low, high = triangles.min(axis=1), triangles.max(axis=1)
    # Ignore supporting slab. Bound all high triangles by vertical clearance alone.
    relevant = (high[:, 2] > 0) & (low[:, 2] < 6.0)
    low, high = low[relevant], high[relevant]
    best = (6.0 - 0.40)**2
    for i in range(0, len(truth) - 1, 16):
        xy = truth[i:i+17, :2]
        # 20 cm footprint radius + 1 cm margin for arc sagitta.
        a = np.r_[xy.min(axis=0) - 0.21, 0]
        b = np.r_[xy.max(axis=0) + 0.21, 0.40]
        sep = np.maximum(np.maximum(a - high, low - b), 0)
        best = min(best, np.sum(sep**2, axis=1).min(initial=best))
    return float(np.sqrt(best))


class Audit:
    """Check provenance after registration. No feedback to the pipeline."""

    def __init__(self, origins, directions, depth, ids, valid):
        self.origins, self.directions, self.depth = origins, directions, depth
        self.ids, self.valid = ids, valid

    def evaluate(self, ranges, selected, xyz):
        truth_hits = self.origins[selected] + self.directions[selected] * self.depth[selected, None]
        error = np.linalg.norm(xyz - truth_hits, axis=1)
        return {
            'rays': len(ranges),
            'hangarFirstHits': int(np.sum((self.ids == 0) & self.valid)),
            'aircraftFirstHits': int(np.sum((self.ids == 1) & self.valid)),
            'measuredReturns': int(np.isfinite(ranges).sum()),
            'retainedAircraft': int(np.sum(self.ids[selected] == 1)),
            'retainedHangar': int(np.sum(self.ids[selected] == 0)),
        }, error
