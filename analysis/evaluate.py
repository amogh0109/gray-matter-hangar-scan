"""Offline evaluation of a completed world-frame scan. All geometry is in metres."""

import argparse
import json
import math
from pathlib import Path

import igl
from experiment_log import capture
import numpy as np
from plyfile import PlyData
from scipy.spatial import cKDTree


HERE = Path(__file__).resolve().parent
PUBLIC = HERE.parent / "public"
RADII_MM = (3, 100)
LIMIT_M = 0.100
BATCH = 200_000


def read_cloud(path):
    vertices = PlyData.read(str(path))["vertex"]
    points = np.column_stack([vertices[key] for key in "xyz"]).astype(np.float64, copy=False)
    if points.shape != (vertices.count, 3) or not np.isfinite(points).all():
        raise ValueError("PLY must have finite scalar x, y and z coordinates")
    return points


def read_transform(path):
    metadata = json.loads(path.read_text(encoding="utf-8-sig")) if path else {}
    scale = float(metadata.get("aircraftScale", 1))
    offset = metadata.get("aircraftOffset", [0, 0, 0])
    if isinstance(offset, dict):
        offset = [offset[key] for key in "xyz"]
    offset = np.asarray(offset, dtype=np.float64)
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError("aircraftScale must be finite and positive")
    if offset.shape != (3,) or not np.isfinite(offset).all():
        raise ValueError("aircraftOffset must be a finite xyz vector")
    return scale, offset


def point_errors(points, vertices, faces):
    """Measure every observation against triangle interiors, edges and vertices."""
    distances_sq = np.empty(len(points))
    if len(points):
        tree = igl.AABB()
        tree.init(vertices, faces)
        for start in range(0, len(points), BATCH):
            batch = slice(start, start + BATCH)
            distances_sq[batch] = tree.squared_distance(vertices, faces, points[batch])[0]
    if not np.isfinite(distances_sq).all() or (distances_sq < 0).any():
        raise ValueError("Invalid mesh distance")
    keep = distances_sq <= LIMIT_M ** 2
    accepted = int(keep.sum())
    rms = math.sqrt(distances_sq[keep].mean()) * 1000 if accepted else None
    return keep, {
        "total": len(points),
        "accepted": accepted,
        "dropped": len(points) - accepted,
        "cutoff_mm": LIMIT_M * 1000,
        "rms_point_to_mesh_mm": rms,
    }


def wilson_percent(hits, n):
    """Approximate 95% interval for a binomial proportion, including zero hits."""
    z = 1.959963984540054
    p = hits / n
    center = p + z**2 / (2 * n)
    delta = z * math.sqrt((p * (1 - p) + z**2 / (4 * n)) / n)
    factor = 100 / (1 + z**2 / n)
    return [0.0 if hits == 0 else factor * (center - delta),
            100.0 if hits == n else factor * (center + delta)]


def coverage(points, vertices, faces, samples, seed):
    # Equal probability per unit area, including the hidden side of the object.
    cumulative = np.cumsum(igl.doublearea(vertices, faces) * 0.5)
    if not len(cumulative) or not 0 < cumulative[-1] < math.inf:
        raise ValueError("Mesh must have positive finite area")
    tree = cKDTree(points)
    rng = np.random.default_rng(seed)
    hits = dict.fromkeys(RADII_MM, 0)
    for start in range(0, samples, BATCH):
        count = min(BATCH, samples - start)
        choice, u, v = rng.random((count, 3)).T
        indices = np.searchsorted(cumulative, choice * cumulative[-1], side="right")
        a, b, c = vertices[faces[indices]].transpose(1, 0, 2)
        # Reflect the half of the unit square outside the barycentric triangle.
        reflect = u + v > 1
        u[reflect] = 1 - u[reflect]
        v[reflect] = 1 - v[reflect]
        surface = a + u[:, None] * (b - a) + v[:, None] * (c - a)
        # cKDTree uses a strict upper bound. Include the exact cutoff too.
        distance = tree.query(surface, distance_upper_bound=math.nextafter(LIMIT_M, math.inf),
                              workers=4)[0]
        for radius in hits:
            hits[radius] += int(np.count_nonzero(distance <= radius / 1000))
    return {
        "mesh_area_m2": float(cumulative[-1]),
        "samples": samples,
        "seed": seed,
        "coverage": {
            f"{radius}mm": {
                "hits": k,
                "percent": 100 * k / samples,
                "wilson_95_percent": wilson_percent(k, samples),
            }
            for radius, k in hits.items()
        },
    }


def evaluate(cloud, mesh, metadata, samples, seed):
    if samples < 1 or seed < 0:
        raise ValueError("Require positive samples and a nonnegative seed")
    points = read_cloud(cloud)
    scale, offset = read_transform(metadata)
    vertices, faces = igl.read_triangle_mesh(str(mesh))
    vertices = vertices * scale + offset
    if not len(faces) or not np.isfinite(vertices).all():
        raise ValueError("Expected a finite triangle mesh")
    keep, stats = point_errors(points, vertices, faces)
    return {
        "inputs": {
            "cloud": cloud.name, "mesh": mesh.name,
            "metadata": metadata.name if metadata else None,
            "aircraftScale": scale, "aircraftOffset": offset.tolist(),
        },
        "points": stats,
        **coverage(points[keep], vertices, faces, samples, seed),
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cloud", type=Path, default=PUBLIC / "run/scan.ply")
    parser.add_argument("--label", help="Describe the change in EXPERIMENTS.md")
    parser.add_argument("--mesh", type=Path, default=PUBLIC / "models/b787_10.stl")
    transform = parser.add_mutually_exclusive_group()
    transform.add_argument("--metadata", type=Path, help="defaults to JSON alongside PLY")
    transform.add_argument("--identity", action="store_true", help="ignore transform metadata")
    parser.add_argument("--samples", type=int, default=1_000_000)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output", type=Path, default=HERE / "metrics.json")
    args = parser.parse_args(argv)
    metadata = args.metadata
    sibling = args.cloud.with_suffix(".json")
    if metadata is None and not args.identity and sibling.is_file():
        metadata = sibling
    output = args.output.resolve()
    if not output.is_relative_to(HERE) or output.suffix.lower() != ".json":
        parser.error("Choose an output JSON inside analysis/")
    if any(path and output == path.resolve() for path in (metadata, args.cloud, args.mesh)):
        parser.error("Output would overwrite an input")
    try:
        result = evaluate(args.cloud, args.mesh, metadata, args.samples, args.seed)
        report = json.dumps(result, indent=2, allow_nan=False)
        output.write_text(report + "\n", encoding="utf-8")
        if argv is None:
            run = json.loads(metadata.read_text(encoding="utf-8-sig")) if metadata else {}
            settings = {k:v for k,v in run.items() if k!='frames'}
            settings.update(cloud=str(args.cloud),mesh=str(args.mesh))
            title = args.label or f"Cloud evaluation · {args.mesh.name} · {args.cloud.name}"
            if not args.label and 'robot' in run:
                title = f"{run['robot']} · {run.get('scanner',{}).get('profileHz','?')} Hz · seed {run.get('seed','?')}"
            capture(title,result,settings)
    except (OSError, ValueError, RuntimeError, KeyError, TypeError) as error:
        parser.error(str(error))
    print(report)


if __name__ == "__main__":
    main()
