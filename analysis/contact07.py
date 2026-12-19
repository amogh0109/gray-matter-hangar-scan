"""Offline Release 07 geometry audit. No scan, class map, control or registration inputs."""
import argparse
from collections import defaultdict
import hashlib
from importlib.metadata import version
import json
import math
from pathlib import Path

import igl
import mujoco as mj
import numpy as np
from scipy.spatial import cKDTree

from .stream_eval import reference

HERE = Path(__file__).resolve().parent
RUN = "edc4a7e5d4bd0ad6ec7603dc"
PAIR = HERE / "history" / f"20261217-054714-861695-safety-pair-{RUN}.json"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def area(t):
    return np.linalg.norm(np.cross(t[..., 1, :] - t[..., 0, :],
                                   t[..., 2, :] - t[..., 0, :]), axis=-1) * .5


def buried(t, signed):
    """Similar-triangle fractions. Strict negative side of a plane, no height band."""
    d = np.sort(signed, axis=1)
    lo, mid, hi = d.T
    frac = (hi <= 0).astype(float)
    frac[lo >= 0] = 0
    crossing = (lo < 0) & (hi > 0)
    one = crossing & (mid >= 0)
    two = crossing & (mid < 0)
    a, b, c = d[one].T
    frac[one] = a*a / ((a-b)*(a-c))
    a, b, c = d[two].T
    frac[two] = 1 - c*c / ((c-a)*(c-b))
    return math.fsum(frac * area(t))


def clip_and_trace(tri):
    """Independent polygon clipping plus topology on exact shared STL edges."""
    graph = defaultdict(set)
    parts = []
    for t in tri:
        poly, cut = [], []
        for p, q in zip(t, np.roll(t, -1, axis=0)):
            if p[2] < 0:
                poly.append(p)
            if (p[2] < 0) != (q[2] < 0):
                a, b = (p, q) if p[2] < 0 else (q, p)
                cut.append((tuple(a), tuple(b)))
                poly.append(a + (b-a)*(-a[2]/(b[2]-a[2])))
        require(len(cut) == 2, "Expected transverse cut")
        x, y = cut
        graph[x].add(y)
        graph[y].add(x)
        for j in range(2, len(poly)):
            parts.append(area(np.array([poly[0], poly[j-1], poly[j]])))
    require(len(graph) == len(tri) and all(len(g) == 2 for g in graph.values()),
            "Non-manifold section")
    loops = 0
    while graph:
        pending = [next(iter(graph))]
        rim_pair = set()
        while pending:
            edge = pending.pop()
            rim_pair.add(edge[0])
            pending.extend(graph.pop(edge, []))
        require(len(rim_pair) == 2, "Unexpected section topology")
        loops += 1
    return math.fsum(parts), loops


def wheel_check(t):
    """Identify geometry independently of miss markers and of assumed wheel dimensions."""
    verts, idx = np.unique(t.reshape(-1, 3), axis=0, return_inverse=True)
    faces = idx.reshape(-1, 3)
    edges = np.column_stack((faces.ravel(), np.roll(faces, 1, axis=1).ravel()))
    rings = defaultdict(set)
    links = set()
    for a, b in edges[verts[edges[:, 0], 2] < 0]:
        if verts[b, 2] < 0:
            links.add(tuple(sorted((a, b))))
    for a, b in edges[verts[edges[:, 0], 1] == verts[edges[:, 1], 1]]:
        rings[a].add(b)
        rings[b].add(a)
    bottom = set(np.flatnonzero(verts[:, 2] < 0))
    require(len(bottom) == 2*len(links) and {v for pair in links for v in pair} == bottom,
            "Bottom edges do not form separate pairs")
    errors = []
    for start in bottom:
        visited, todo = set(), [start]
        while todo:
            i = todo.pop()
            if i in visited:
                continue
            visited.add(i)
            require(len(rings[i]) == 2, "Broken circular rim")
            todo.extend(rings[i])
        p = verts[sorted(visited)][:, [0, 2]]
        require(len(p) == 24 and np.min(p[:, 1]) == verts[start, 2], "Unexpected rim")
        r = np.linalg.norm(p-p.mean(axis=0), axis=1)
        errors.append(float(np.max(np.abs(r-r.mean()))))
    require(max(errors) < 5e-6, "Non-circular geometry")
    return dict(paired_bottom_edges=len(links), circular_rings=len(bottom),
                vertices_per_ring=24, max_radius_residual_m=max(errors))


def support(t, planes):
    """Require containment of each entire candidate triangle in a single floor facet."""
    best = np.full(len(t), -np.inf)
    z = np.empty(t.shape[:2])
    for p in planes:
        basis = p[1:, :2] - p[0, :2]
        uv = (t[:, :, :2] - p[0, :2]) @ np.linalg.inv(basis)
        bary = np.concatenate((1-uv.sum(axis=2, keepdims=True), uv), axis=2)
        margin = bary.min(axis=(1, 2))
        take = margin > best
        z[take] = bary[take] @ p[:, 2]
        best[take] = margin[take]
    require(np.min(best) > 0, "Unresolved slab boundary")
    return z


def compiled(paths, obj, floor):
    # Match the sealed static mesh declarations only. No simulator worker or scan.
    model = mj.MjModel.from_xml_string(
        '<mujoco><compiler fusestatic="false"/><asset>' +
        ''.join(f'<mesh name="{k}" file="{k}.stl" inertia="shell"/>' for k in paths) +
        '</asset><worldbody>' +
        ''.join(f'<geom name="{k}" type="mesh" mesh="{k}" group="0"/>' for k in paths) +
        '</worldbody></mujoco>', {k+'.stl': p.read_bytes() for k, p in paths.items()})
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    out = {}
    for name, raw in (("object", obj), ("hangar", floor)):
        g = model.geom(name).id
        m = model.geom_dataid[g]
        v, f = model.mesh_vertadr[m], model.mesh_faceadr[m]
        x = model.mesh_vert[v:v+model.mesh_vertnum[m]].astype(float)
        x = x @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g]
        tri = x[model.mesh_face[f:f+model.mesh_facenum[m]]]
        require(tri.shape == raw.shape, "Compiled triangle count")
        # MuJoCo can reorder faces. Match one-to-one on centroids.
        dist, perm = cKDTree(tri.mean(axis=1)).query(raw.mean(axis=1))
        require(dist.max() < 1e-5 and len(np.unique(perm)) == len(raw), "Face mismatch")
        out[name] = tri[perm]
    return out


def audit(result, release):
    req = json.loads((result / "request.json").read_text())
    pair = json.loads(PAIR.read_text())
    manifest = json.loads((release / "files.json").read_text())
    obj = HERE.parent / "public/models/b787_10.stl"
    floor = release / "public/models/Hangar_model.stl"
    require(sha(PAIR) == 'ec678ee52df4fda12a7d70a87a9240e597a6a5f6b19101a8da159541e142b92a'
            and req["key"] == pair["run"] == RUN, "Release identity")
    require(req["upload_sha256"] == sha(obj) == pair["mesh_sha256"], "Upload mismatch")
    require(sha(result/"summary.json") == pair["provenance"]["summary_sha256"],
            "Sealed run summary mismatch")
    require(sha(release/"files.json") == req["source_manifest_sha256"] ==
            "d339b6d8471b9e173d99aaf11de22739a61b9ced3239ef980d5598c0fb33ff47", "Manifest mismatch")
    for file in ("rebuild/engine_scene.py", "rebuild/native.py", "rebuild/native_sensor.py",
                 "rebuild/mobile_physics.py"):
        require(sha(release/file) == manifest[file], "Source mismatch")
    require(sha(floor) == sha(HERE.parent/"public/models/Hangar_model.stl") ==
            "cb89b50e0e96f290c0e971c1e5ae00c18b4b4fd3ed5c4d58014fffac062ab006", "Hangar mismatch")
    v, f = igl.read_triangle_mesh(str(obj))
    h, i = igl.read_triangle_mesh(str(floor))
    t, ht = v[f], h[i]
    denom, draws = reference(v, f)
    require(denom == pair["merged"]["mesh_area_m2"] and
            hashlib.sha256(draws.astype("<f8")).hexdigest() ==
            pair["provenance"]["sample_xyz_f64le_sha256"], "Sample or denominator mismatch")
    z = t[:, :, 2]
    coincident = (z == 0).all(axis=1)
    shared = math.fsum(area(t[coincident]))
    top = (ht[:, :, 2] == 0).all(axis=1)
    base = (ht[:, :, 2] == -.5).all(axis=1)
    require(np.all(np.cross(ht[top, 1]-ht[top, 0], ht[top, 2]-ht[top, 0])[:, 2] > 0),
            "Unexpected floor face direction")
    require(np.min(abs(z)) > 1e-5, "Possible tangent or coplanar facet: inspect independently")
    cut = z.min(1) < 0
    require((z[cut].max(1) > 0).all(), "Fully buried triangles")
    require((support(t[cut], ht[top]) == 0).all() and
            (support(t[cut], ht[base]) < z[cut]).all(), "Not over actual slab")
    clipped, loops = clip_and_trace(t[cut])
    a = buried(t[cut], z[cut])
    wheels = wheel_check(t)
    require(abs(clipped-a) < 1e-12 and wheels["paired_bottom_edges"] == loops, "Cross-check")
    reproj = compiled({"hangar":floor, "object":obj}, t, ht)
    variants = {}
    for name, dtype in (("mujoco_world", np.float64), ("native_ray_f32", np.float32)):
        aircraft = reproj["object"].astype(dtype).astype(float)
        slab = reproj["hangar"][top].astype(dtype).astype(float)
        require(np.max(abs(slab[:, :, 2])) < 1e-5 and
                aircraft[~cut, :, 2].min() > 1e-5, "Possible additional intersections")
        candidate = aircraft[cut]
        delta = candidate[:, :, 2] - support(candidate, slab)
        require((delta.min(1) < 0).all() and (delta.max(1) > 0).all(), "Cut changed")
        variants[name] = dict(max_abs_floor_z_m=float(abs(slab[:, :, 2]).max()),
                              min_vertical_gap_m=float(delta.min()),
                              buried_m2=buried(candidate, delta),
                              coplanar_faces=int((delta == 0).all(axis=1).sum()))
    return dict(run=RUN, role="Offline geometry only. No sensing or planning.",
                inputs=dict(aircraft_sha256=sha(obj), hangar_sha256=sha(floor),
                            request_sha256=sha(result/"request.json"), paired_sha256=sha(PAIR),
                            source_manifest_sha256=sha(release/"files.json"),
                            script_sha256=sha(Path(__file__))),
                packages={k:version(k) for k in ("libigl","mujoco","numpy","scipy")},
                reference_faces=len(t), hangar_faces=len(ht), upward_floor_facets=int(top.sum()),
                reference_m2=denom, cross_product_total_m2=math.fsum(area(t)),
                min_signed_z_m=float(z.min()), min_abs_vertex_z_m=float(np.abs(z).min()),
                min_unsigned_surface_distance_m=0, geometry="intersecting",
                crossing_triangles=int(cut.sum()), below_vertices_unique=len(np.unique(v[v[:,2]<0],axis=0)),
                contours=loops, wheel_geometry=wheels, coplanar_triangles=int(coincident.sum()),
                coincident_m2=shared, coincident_pct=100*shared/denom, physical_loaded_patch_m2=None,
                buried_m2=a, buried_pct=100*a/denom, clip_check_m2=clipped,
                sensitivity=[dict(floor_shift_m=s, buried_m2=buried(t[cut],z[cut]-s),
                                  coincident_m2=math.fsum(area(t[(z==s).all(1)])))
                             for s in (-1e-5,-1e-6,0,1e-6,1e-5)],
                precision=variants,
                sample_check=dict(seed=pair["merged"]["seed"], total=len(draws),
                                  sha256=pair["provenance"]["sample_xyz_f64le_sha256"],
                                  below=int((draws[:,2]<0).sum()), coincident=int((draws[:,2]==0).sum())))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result", type=Path)
    parser.add_argument("release", type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.result, args.release), indent=2, allow_nan=False))
