"""Static fixture contact audit. Never imported by registration."""

from itertools import combinations

import igl
from igl.copyleft import cgal
import mujoco as mj
import numpy as np

from .engine_scene import Rays, world_mesh


def intersection(a, b, inside=None):
    """CGAL surface intersection and a winding test for full containment."""
    va, fa = a
    vb, fb = b
    lo, hi = va.min(0), va.max(0)
    tri = vb[fb]
    subset = fb[((tri.max(1) >= lo) & (tri.min(1) <= hi)).all(1)]
    if len(subset):
        pairs = cgal.intersect_other(va, fa, vb, subset, detect_only=True, first_only=True)[0]
        if len(pairs):
            i, j = pairs[0]
            hit, planar, p, q = igl.tri_tri_intersection_test_3d(
                *va[fa[i]][:, None], *vb[subset[j]][:, None])
            if hit and not planar:
                return ((p + q)/2).ravel(), 'triangle intersection'
            # Coplanar overlap has no unique intersection segment.
            return va[fa[i]].mean(0), 'overlap, representative face center'
    if inside is not None:
        if inside[0]:
            return va[0], 'contained vertex'
        if inside[1]:
            return vb[0], 'contained vertex'
        return None
    for vertices, other, faces in ((va, vb, fb), (vb, va, fa)):
        p = vertices[:1]
        if (p >= other.min(0)).all() and (p <= other.max(0)).all():
            if abs(igl.winding_number(other, faces, p).item()) > .5:
                return p[0], 'contained vertex'
    return None


def contacts(model):
    # Fixed bodies are welded in MuJoCo. Explicitly query each distinct
    # scanner/scene or scanner/scanner pair. Hull overlap alone is unreliable
    # for a hollow building, so confirm all AABB candidates against triangles.
    data = Rays(model).data
    meshes = [world_mesh(model, data, i) for i in range(model.ngeom)]
    bounds = [(v.min(0), v.max(0)) for v, _ in meshes]
    inside = np.zeros((len(meshes), len(meshes)), bool)
    probes = np.array([v[0] for v, _ in meshes])
    for i, (lo, hi) in enumerate(bounds):
        select = ((probes >= lo) & (probes <= hi)).all(1) & (model.geom_bodyid != model.geom_bodyid[i])
        if select.any():
            inside[i, select] = np.abs(igl.winding_number(*meshes[i], probes[select])) > .5
    events = []
    for a, b in combinations(range(model.ngeom), 2):
        if model.geom_bodyid[a] == model.geom_bodyid[b]:
            continue  # one rigid assembly, or object and hangar (both world)
        if (bounds[a][1] < bounds[b][0]).any() or (bounds[b][1] < bounds[a][0]).any():
            continue
        distance = mj.mj_geomDistance(model, data, a, b, 1., None)
        contact = intersection(meshes[b], meshes[a], (inside[a, b], inside[b, a]))
        if contact:
            xyz, kind = contact
            events.append(dict(time=0., parts=[model.geom(a).name, model.geom(b).name],
                               xyz=xyz.tolist(), kind=kind, hullDistanceM=float(distance)))
    return events
