"""Prepare a deterministic display-only sample of the sealed R15 XYZ PLY."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def sample(stream, header, start, count, groups, rng):
    """Sample a small window in each disjoint row interval, avoiding a full PLY read."""
    chunks = []
    for index in range(groups):
        lo = start + index * count // groups
        hi = start + (index + 1) * count // groups
        width = min(1024, hi - lo)
        first = int(rng.integers(lo, hi - width + 1))
        stream.seek(header + first * 12)
        rows = np.frombuffer(stream.read(width * 12), dtype="<f4").reshape(-1, 3)
        if len(rows) != width:
            raise ValueError("Incomplete source PLY")
        selected = np.sort(rng.choice(width, min(width, 128), replace=False))
        chunks.append(rows[selected])
    points = np.ascontiguousarray(np.concatenate(chunks), dtype="<f4")
    if not np.isfinite(points).all():
        raise ValueError("Nonfinite coordinates in display sample")
    return points


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    source = args.run / "aggregate.ply"
    receipt_file = args.run / "aggregate-export.json"
    assessment_file = args.run / "continuation-assessment.json"
    receipt = json.loads(receipt_file.read_bytes())
    assessment = json.loads(assessment_file.read_bytes())
    assert digest(assessment_file) == receipt["assessment_sha256"]
    assert digest(args.run / "continuation-manifest.json") == receipt["source_manifest_sha256"]
    total = receipt["point_count"]
    fixed_count = receipt["sources"][0]["points"]
    assert assessment["merged"]["points"]["total"] == total
    assert source.stat().st_size == receipt["bytes"]
    rng = np.random.default_rng(1518)
    with source.open("rb") as stream:
        header = b""
        while not header.endswith(b"end_header\n"):
            line = stream.readline(256)
            if not line or len(header) > 1024:
                raise ValueError("Unexpected PLY header")
            header += line
        expected = ("ply\nformat binary_little_endian 1.0\ncomment metres Z up\n"
                    f"element vertex {total}\nproperty float x\nproperty float y\nproperty float z\nend_header\n")
        assert header == expected.encode("ascii")
        assert len(header) + 12 * total == source.stat().st_size
        fixed = sample(stream, len(header), 0, fixed_count, 3200, rng)
        wrist = sample(stream, len(header), fixed_count, total - fixed_count, 1600, rng)
    args.output.mkdir(parents=True, exist_ok=True)
    for name, points in (("fixed.xyz", fixed), ("wrist.xyz", wrist)):
        (args.output / name).write_bytes(points.tobytes())
    preview = args.output / "preview.ply"
    with preview.open("wb") as stream:
        stream.write(("ply\nformat binary_little_endian 1.0\ncomment metres Z up, display subset of final aggregate\n"
                      f"element vertex {len(fixed) + len(wrist)}\nproperty float x\nproperty float y\n"
                      "property float z\nend_header\n").encode("ascii"))
        stream.write(fixed.tobytes())
        stream.write(wrist.tobytes())
    meta = {
        "title": "R15 final staged aggregate",
        "date": assessment["time"],
        "assessment": assessment["merged"],
        "full_ply_bytes": receipt["bytes"],
        "full_ply_sha256": receipt["sha256"],
        "assessment_sha256": receipt["assessment_sha256"],
        "source_manifest_sha256": receipt["source_manifest_sha256"],
        "fixed_rows": fixed_count,
        "wrist_rows": total - fixed_count,
        "preview_fixed": len(fixed),
        "preview_wrist": len(wrist),
        "preview_sha256": digest(preview),
        "preview_method": "Seed 1518; sampled native XYZ windows within disjoint row intervals of the sealed PLY separately for fixed and wrist streams. Display only.",
    }
    (args.output / "result.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    print(f"Preview: {len(fixed) + len(wrist):,} measured rows | {preview.stat().st_size:,} bytes")


if __name__ == "__main__":
    main()
