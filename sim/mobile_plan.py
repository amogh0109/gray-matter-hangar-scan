"""Propose a base route and observations from registered XYZ only. Never dispatch it."""

from pathlib import Path
from hashlib import sha256
import json
import os
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
from scipy import ndimage, sparse
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[1]
INPUT = ROOT / 'analysis/.staging'
OUTPUT = ROOT / 'public/mobile/route.json'
STATIONS = [f'{folder}/{i}.bin' for i, folder in enumerate(
    ['fixed'] * 4 + ['raised'] * 4 + ['roof'], 1)]
CELL = 0.10
LIMIT = np.array([34., 30.])  # interior planning box, 6 m inset from hangar walls
SHAPE = tuple((2 * LIMIT / CELL).astype(int) + 1)
START = (0., -29.)  # proposed commissioning location, not a localization input
MAX_DISTANCE = 90.
MAX_STOPS = 12
HEIGHT = 1.25
BUFFER = 0.50
VOXEL = 0.12
ARM = ROOT / 'public/mobile/mycobot_280_pi.urdf'
MOUNT = np.array(json.loads((ARM.parent / 'poses.json').read_text())['mount'])
CAMERA_OFFSET = .04


class Wrist:
    """Static URDF screening. Assumes a camera looking along flange +Z."""
    def __init__(self):
        joints = ET.parse(ARM).findall("joint[@type='revolute']")
        if len(joints) != 6:
            raise ValueError('Expected six revolute joints')
        self.frames = []
        self.bounds = []
        for joint in joints:
            origin = joint.find('origin')
            if not np.array_equal(np.fromstring(joint.find('axis').get('xyz'), sep=' '), [0, 0, 1]):
                raise ValueError('Unexpected joint axis')
            orientation = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy'), sep=' '))
            self.frames.append((np.fromstring(origin.get('xyz'), sep=' '), orientation.as_matrix()))
            self.bounds.append([float(joint.find('limit').get(k)) for k in ('lower', 'upper')])

    def forward(self, angles):
        p, r = MOUNT.copy(), np.eye(3)
        joints = []
        for (xyz, orientation), angle in zip(self.frames, angles, strict=True):
            p = p + r @ xyz
            joints.append(p)
            c, s = np.cos(angle), np.sin(angle)
            r = r @ orientation @ [[c, -s, 0], [s, c, 0], [0, 0, 1]]
        return p + CAMERA_OFFSET * r[:, 2], r[:, 2], np.array(joints)

    def screen(self, base, aim, tree):
        delta = aim[:2] - base
        yaw = np.arctan2(delta[1], delta[0])
        target = np.array([np.linalg.norm(delta), 0., aim[2]])
        # Leave tool roll at zero. Fit optical direction with soft position prior.
        seed = np.array([.25, -1.35, .85, .1, 0., 0.])

        def residual(q):
            camera, axis, _ = self.forward(q)
            line = target - camera
            return np.r_[axis - line / np.linalg.norm(line),
                         .04 * (camera - MOUNT - [.28, 0, .24]), .001 * (q - seed)]

        q = least_squares(residual, seed, bounds=np.array(self.bounds).T, max_nfev=35).x
        camera, axis, joints = self.forward(q)
        depth = np.linalg.norm(target - camera)
        off = np.linalg.norm(target - (camera + depth * axis))
        if (off > .002 or not .20 <= depth <= .60 or
                np.linalg.norm(joints[-1] - joints[0]) > .28 or
                joints[:, 2].min() < .21 or camera[2] < .24):
            return None
        camera = Rotation.from_euler('z', yaw).apply(camera) + np.r_[base, 0]
        ray = aim + np.linspace(.08/depth, 1, 32)[:, None] * (camera - aim)
        if tree.query(ray)[0].min() < .045:
            return None
        return dict(yaw=float(yaw), jointsRad=q.tolist(), camera=camera.tolist(),
                    standoffM=float(depth), centerlineMissM=float(off))


def read_observations(folder):
    points, ids, sources = [], [], []
    for i, name in enumerate(STATIONS, 1):
        data = (folder / name).read_bytes()
        if not data or len(data) % 12:
            raise ValueError(f'Invalid XYZ stream {name}')
        records = np.frombuffer(data, '<f4').reshape(-1, 3)
        if not np.isfinite(records).all():
            raise ValueError(f'Nonfinite XYZ in {name}')
        # All low endpoints contribute to obstacle rejection, including isolated hits.
        low = records[(records[:, 2] <= HEIGHT) &
                      (np.abs(records[:, :2]) <= LIMIT + 1).all(axis=1)]
        points.append(low)
        ids.append(np.full(len(low), i))
        sources.append(dict(file=name, records=len(records), sha256=sha256(data).hexdigest()))
    return np.concatenate(points), np.concatenate(ids), sources


def cells(xy):
    return np.rint((xy + LIMIT) / CELL).astype(int)


def world(ij):
    return np.round(ij * CELL - LIMIT, 5)


def graph(points):
    pad = 10
    hits = np.zeros(tuple(n + 2*pad for n in SHAPE), bool)
    hits[tuple((cells(points[:, :2]) + pad).T)] = True
    # Close small measurement holes and block the enclosed interior of silhouettes.
    blocked = ndimage.binary_fill_holes(ndimage.binary_closing(hits, iterations=2)) | hits
    distances = ndimage.distance_transform_edt(~blocked)[pad:-pad, pad:-pad] * CELL
    # Cover rounding of both measurement and closest point along diagonal edges.
    allowed = distances >= BUFFER + np.sqrt(2) * CELL
    grid = np.arange(allowed.size).reshape(SHAPE)
    rows, cols, weights = [], [], []
    for dx, dy in [(1, 0), (0, 1), (1, 1), (1, -1)]:
        u = np.s_[:SHAPE[0]-dx, max(0, -dy):SHAPE[1]-max(0, dy)]
        v = np.s_[dx:, max(0, dy):SHAPE[1]+min(0, dy)]
        ok = allowed[u] & allowed[v]
        if dx and dy:
            ok &= allowed[u[0], v[1]] & allowed[v[0], u[1]]
        a, b = grid[u][ok], grid[v][ok]
        rows.append(a)
        cols.append(b)
        weights.append(np.full(len(a), CELL * np.hypot(dx, dy)))
    edges = sparse.csr_matrix((np.concatenate(weights),
                               (np.concatenate(rows), np.concatenate(cols))),
                              shape=(grid.size, grid.size))
    return edges + edges.T, allowed


def weak_views(points, ids, allowed):
    # Per-voxel distinct viewpoints and return count. Each aim is a measured XYZ.
    _, first, labels, counts = np.unique(np.floor(points / VOXEL).astype(int), axis=0,
                          return_index=True, return_inverse=True, return_counts=True)
    labels = labels.ravel()
    masks = np.zeros(len(first), dtype=np.int32)
    np.bitwise_or.at(masks, labels, 1 << (ids - 1))
    support = np.array([int(m).bit_count() for m in masks])
    aims = points[first].astype(float)
    valid = (support <= 2) & (counts >= 5) & (aims[:, 2] > .16) & (aims[:, 2] < 1.04)
    valid &= (np.abs(aims[:, :2]) < LIMIT - 1).all(axis=1)
    tree = cKDTree(points)
    options = []
    angles = np.arange(16) * np.pi / 8
    ring = .71 * np.column_stack((np.cos(angles), np.sin(angles)))
    for j in np.flatnonzero(valid):
        aim = aims[j]
        patch = points[tree.query_ball_point(aim, .14)]
        if len(patch) < 15:
            continue
        eig, axes = np.linalg.eigh(np.cov(patch.T))
        if eig[1] < .00025 or eig[0] > .18 * eig[1]:
            continue
        ij = cells(aim[:2] + ring)
        ij = ij[allowed[tuple(ij.T)]]
        if not len(ij):
            continue
        origins = np.column_stack((world(ij), np.full(len(ij), .45)))
        delta = origins - aim
        incidence = np.abs(delta @ axes[:, 0]) / np.linalg.norm(delta, axis=1)
        for k in np.argsort(-incidence):
            if incidence[k] < .50:
                break
            # Reject intervening measured surfaces. The farthest 8 cm at the
            # target are excluded to avoid treating the patch itself as a blocker.
            samples = aim + np.linspace(.11, 1., 32)[:, None] * delta[k]
            if tree.query(samples)[0].min() < .045:
                continue
            quality = incidence[k] / (support[j] * np.log2(2 + counts[j]))
            node = int(np.ravel_multi_index(ij[k], SHAPE))
            options.append((node, aim, float(quality), int(masks[j]), int(counts[j])))
            break
    return options


def route(points, ids):
    if not len(points):
        raise ValueError('No measured low surfaces')
    edges, allowed = graph(points)
    start = cells(np.array(START))
    if not allowed[tuple(start)]:
        raise ValueError('Proposed launch overlaps inflated observations')
    options = weak_views(points, ids, allowed)
    wrist = Wrist()
    tree = cKDTree(points)
    # Insert each new observation where it adds the least path length. Store
    # shortest-path trees only for chosen stops (at most MAX_STOPS + 1).
    nodes = [int(np.ravel_multi_index(start, SHAPE))]
    trees = {}
    stops = []
    length = 0.
    while options and len(stops) < MAX_STOPS:
        for node in nodes:
            if node not in trees:
                trees[node] = dijkstra(edges, indices=node, return_predecessors=True,
                                       limit=MAX_DISTANCE)
        candidates = np.array([o[0] for o in options])
        costs = np.array([trees[n][0][candidates] for n in nodes])
        nearest = costs.min(axis=0)
        for k in range(len(nodes) - 1):
            costs[k] += costs[k+1] - trees[nodes[k]][0][nodes[k+1]]
        best = costs.argmin(axis=0)
        detour = costs.min(axis=0)
        scores = np.array([o[2] for o in options]) / (7. + detour)
        eligible = (nearest >= .6) & (length + detour <= MAX_DISTANCE)
        rejected = set()
        for j in np.argsort(-scores, kind='stable'):
            if not eligible[j]:
                continue
            node, aim, _, mask, count = options[j]
            pose = wrist.screen(world(np.array(np.unravel_index(node, SHAPE))), aim, tree)
            if pose is not None:
                break
            rejected.add(j)
        else:
            break
        slot = int(best[j])
        nodes.insert(slot+1, node)
        length += detour[j]
        stops.insert(slot, dict(aim=aim.tolist(),
                                observedBy=[i+1 for i in range(9) if mask & (1 << i)],
                                voxelReturns=count, **pose))
        options = [o for i, o in enumerate(options)
                   if i not in rejected and np.linalg.norm(o[1] - aim) > 2.]
    if not stops:
        raise ValueError('No admissible observations within budget')
    path = [nodes[0]]
    for node, stop in zip(nodes[1:], stops):
        previous = trees[path[-1]][1]
        branch = [node]
        while branch[-1] != path[-1]:
            branch.append(int(previous[branch[-1]]))
        path.extend(branch[-2::-1])
        stop['index'] = len(path) - 1
    xy = world(np.array(np.unravel_index(path, SHAPE)).T)
    # Each edge stays within half its length of a checked endpoint.
    gap = cKDTree(points[:, :2]).query(xy)[0].min() - CELL / np.sqrt(2)
    if gap < BUFFER:
        raise ValueError('Measured obstacle margin failed')
    return dict(path=xy.tolist(), stops=stops, lengthM=round(float(length), 5),
                status='proposal_only', executionAllowed=False,
                requires='Confirm launch and every swept segment by local sensing before motion',
                robot='myAGV + myCobot 280 Pi', units='m', voxelM=VOXEL,
                assumedMountM=MOUNT.tolist(), assumedFlangePlusZM=CAMERA_OFFSET,
                armUrdfSha256=sha256(ARM.read_bytes()).hexdigest(),
                lowEndpointCeilingM=HEIGHT, measuredXYGapLowerBoundM=float(gap),
                travelBudgetM=MAX_DISTANCE, stopBudget=MAX_STOPS,
                newMobileReturns=0, coverageGain=None)


def main():
    points, ids, sources = read_observations(INPUT)
    result = route(points, ids)
    result['sources'] = sources
    OUTPUT.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.NamedTemporaryFile('w', delete=False, dir=OUTPUT.parent, suffix='.tmp') as f:
        json.dump(result, f, allow_nan=False, separators=(',', ':'))
    os.replace(f.name, OUTPUT)
    print(len(result['path']), 'waypoints,', len(result['stops']), 'stops,',
          result['lengthM'], 'metres, measured XY margin', result['measuredXYGapLowerBoundM'])


if __name__ == '__main__':
    main()
