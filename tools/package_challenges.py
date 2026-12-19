"""Bundle and verify the current nine-station fixtures, excluding viewer maps."""
import json
import math
from io import BytesIO
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

PUBLIC = Path(__file__).resolve().parents[1] / "public"
ROOT = PUBLIC / "challenges"


def layout(result):
    return [(s["id"], s["xyz"], s.get("inverted", False)) for s in result["stations"]]


def main():
    baseline = layout(json.loads((PUBLIC / "fixed/raised/refined/roof/results.json").read_bytes()))
    ids = list(range(1, 10))
    if [s[0] for s in baseline] != ids:
        raise ValueError("Expected S01 through S09")
    files = {"README.md": (ROOT / "README.md").read_bytes()}
    for name in ("die", "manifold", "spool"):
        for filename in (name + ".stl", "results.json", "witness.json"):
            key = f"{name}/{filename}"
            files[key] = (ROOT / key).read_bytes()
        result = json.loads(files[f"{name}/results.json"])
        witness = json.loads(files[f"{name}/witness.json"])
        proof = result["proof"]
        if layout(result) != baseline or [c["id"] for c in proof["checks"]] != ids:
            raise ValueError(f"{name} has a stale station layout or obstruction check")
        # The evaluator projects the requested witness onto the float32 STL.
        if math.dist(proof["witness"], witness) > 1e-5:
            raise ValueError(f"{name} witness mismatch")
    data = BytesIO()
    with ZipFile(data, "w", ZIP_DEFLATED) as archive:
        for key, content in files.items():
            archive.writestr(key, content)
    with ZipFile(data) as archive:
        if archive.testzip() or {key: archive.read(key) for key in archive.namelist()} != files:
            raise ValueError("Failed to verify archive contents")
    (ROOT / "three-test-objects.zip").write_bytes(data.getvalue())
    print(f"Verified and packed {len(files)} files for S01–S09.")


if __name__ == "__main__":
    main()
