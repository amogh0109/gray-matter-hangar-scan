"""Registration boundary. Only range observations and the public building map.

No scene object, simulator poses, ray labels, asset files or random seeds here.
"""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class Observation:
    azimuth: np.ndarray
    elevation: np.ndarray
    ranges: np.ndarray

    def directions(self, indices):
        i, j = np.divmod(indices, len(self.elevation))
        a, e = self.azimuth[i], self.elevation[j]
        return np.column_stack((np.cos(a)*np.cos(e), np.sin(a)*np.cos(e), np.sin(e)))


@dataclass(frozen=True)
class Estimate:
    origin: np.ndarray
    rotation: np.ndarray
    rms_m: float
    inliers: int


def estimate(obs):
    """Register to the known 80 by 72 m walls and floor, nominal +X alignment.

    The scanner installation has a coarse keyed azimuth, with no known position.
    Try both possible vertical orientations. Rank by measured plane consensus.
    """
    ranges = obs.ranges.ravel()
    indices = np.flatnonzero(np.isfinite(ranges))
    if len(indices) < 600:
        raise ValueError('Insufficient returns to register against hangar')
    # Uniform subsample in acquisition order, independent of scene identity.
    indices = indices[np.linspace(0, len(indices)-1, min(70000, len(indices)), dtype=int)]
    p = obs.directions(indices) * ranges[indices, None]
    candidates = []
    for sign in (1, -1):
        rot = np.diag([1., sign, sign])
        points = p @ rot.T
        low, high = np.quantile(points, [.001, .999], axis=0)
        t = -(low + high) * .5
        t[2] = -low[2]
        # The two parallel walls and floor provide independent constraints.
        # Use all five planes, controlling bias from a nearby densely seen wall.
        for gate in (.38, .16, .07, .035, .02, .015):
            local = p @ rot.T
            world = local + t
            equations, errors = [], []
            for axis, plane in ((0, -40), (0, 40), (1, -36), (1, 36), (2, 0)):
                residual = world[:, axis] - plane
                select = np.flatnonzero(np.abs(residual) < gate)
                if len(select) < 40:
                    continue
                select = select[::max(1, len(select)//3500)]
                normal = np.eye(3)[axis]
                jac = np.column_stack((np.tile(normal, (len(select), 1)),
                                       np.cross(local[select], normal)))
                equations.append(jac)
                errors.append(residual[select])
            if not errors:
                break
            err = np.concatenate(errors)
            delta, _, rank, _ = np.linalg.lstsq(np.vstack(equations), -err, rcond=None)
            if rank != 6:
                break
            t += delta[:3]
            rot = Rotation.from_rotvec(delta[3:]).as_matrix() @ rot
        else:
            w = p @ rot.T + t
            near = np.abs(np.column_stack((np.abs(w[:, 0])-40, np.abs(w[:, 1])-36, w[:, 2])))
            support = (near < .015).sum(axis=0)
            if support.min() >= 80 and 0 < t[2] < 31 and np.all(np.abs(t[:2]) < [40, 36]):
                candidates.append((support.sum(), Estimate(t, rot, float(np.sqrt(np.mean(err**2))),
                                                            int(support.sum()))))
    if not candidates:
        raise ValueError('No well-constrained hangar registration. Refusing unregistered points.')
    return max(candidates, key=lambda c: c[0])[1]


def register(obs, pose, mapped_distance, foreground=None):
    """Select measured foreground using estimated rays and empty-building distances."""
    ranges = obs.ranges.ravel()
    idx = np.flatnonzero(np.isfinite(ranges))
    dirs = obs.directions(idx) @ pose.rotation.T
    xyz = pose.origin + dirs * ranges[idx, None]
    # Suppress only the known shell and supporting floor first. Keep the
    # original unfiltered measurement evidence separately for navigation.
    interior = (np.all(np.abs(xyz[:, :2]) < [39.96, 35.96], axis=1) &
                (xyz[:, 2] > .04))
    idx = idx[interior]
    points, rays = xyz[interior], dirs[interior]
    if foreground is not None:
        candidate = foreground(points.astype('<f4'))
        points, rays, idx = points[candidate], rays[candidate], idx[candidate]
    expected = mapped_distance(pose.origin, rays)
    keep = (expected > 0) & (ranges[idx] < expected - .06)
    return points[keep].astype('<f4'), idx[keep]
