"""Read-only P40 GST installation check. No worker imports or object reads."""
import argparse
import ast
import hashlib
from importlib import metadata
import json
import os
from pathlib import Path
import shutil
import struct
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
KIT = "rebuild/mobile_assets/"
SPEC = "research/industrial/"


def load(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def check(root, mode, sample, space, selected="trial-p40-gst", faro=False):
    manifest = load(HERE / "local-assets.json")
    failures = []
    notes = []

    def require(ok, message):
        if not ok:
            failures.append(message)
        return ok

    def present(name):
        p = root / name
        return require(p.is_file() and p.stat().st_size > 0, "Missing or empty " + name)

    def pinned(name, expected, mesh=False):
        if not present(name):
            return False
        p = root / name
        if "bytes" in expected and not require(p.stat().st_size == expected["bytes"], "Size " + name):
            return False
        with p.open("rb") as handle:
            if mesh:
                count = struct.unpack("<I", handle.read(84)[80:])[0]
                require(0 < count <= 200000 and 84 + 50 * count == p.stat().st_size,
                        "Invalid runtime STL count " + name)
                handle.seek(0)
            return require(hashlib.file_digest(handle, "sha256").hexdigest() == expected["sha256"],
                           "SHA256 mismatch " + name)

    require(sys.version_info[:2] == (3, 11) and sys.maxsize > 2**32, "Expected 64-bit Python 3.11")
    groups = ["all"]
    if mode != "batch":
        groups += ["interactive"] + (["desktop", "web"] if mode == "all" else [mode])
    files = [name for group in groups for name in manifest["required"][group]]
    files.append(SPEC + selected + ".json")
    for name in files:
        if present(name) and name.endswith(".py"):
            ast.parse((root / name).read_text(encoding="utf-8-sig"), filename=name)
    pins = (root / "rebuild/requirements.txt").read_text(encoding="utf-8-sig").splitlines()
    for line in pins:
        if not line.strip() or line.startswith("#"):
            continue
        package, expected = line.strip().split("==")
        try:
            actual = metadata.version(package)
        except metadata.PackageNotFoundError:
            actual = "absent"
        require(actual == expected, f"{package} expected {expected}, found {actual}")
    notes.append(f"{len(files)} required paths, {len(pins)} pinned package rows")
    for group in (["hangar", "optional_faro"] if faro else ["hangar"]):
        for name, spec in manifest[group].items():
            pinned(name, spec)
    if faro:
        notes.append("Additional FARO asset hash checked")
    if sample:
        present(manifest["optional_sample_presence_only"])
        notes.append("787 sample checked for presence only")
    if pinned(KIT + "sources.json", manifest["robot_provenance"]):
        records = load(root / KIT / "sources.json")
        names = {row["filename"] for row in records}
        require(len(names) == 16 and set(manifest["source_notices"]) <= names,
                "Robotnik sources or license records incomplete")
        for row in records:
            pinned(KIT + row["filename"], row)
        notes.append(f"{len(records)} source hashes including two notices")
    for name, spec in manifest["robot_meshes"].items():
        pinned(KIT + name, spec, mesh=True)
    notes.append(f"{len(manifest['robot_meshes'])} runtime robot meshes")
    layout = load(root / SPEC / (selected + ".json"))
    head = load(root / SPEC / "p40-used.json")
    for key, data in [(selected, layout), ("p40-used", head)]:
        canonical = json.dumps(data, sort_keys=True, separators=(",", ":")).encode()
        require(hashlib.sha256(canonical).hexdigest() == manifest["canonical_json_sha256"][key],
                "Configuration drift " + key)
    robot = load(root / "rebuild/mobile_config.json")
    ids = [s["id"] for s in layout["stations"]]
    mobile = sum(s["quantity"] for s in robot["sensors"])
    require(ids == head["station_ids"] == [i for i in range(1, 18) if i != 10]
            and all(s["inverted"] is False for s in layout["stations"])
            and layout["mesh"] == "research.industrial.p40_gst", "GST layout mismatch")
    require(mobile == head["reserved_mobile_sensor_count"] == layout["reserved_mobile_sensor_count"] == 4,
            "Unexpected sensor allocation")
    require(head["model"] == "Leica ScanStation P40" and
            head["profiles"]["0.8mm-120m-normal"] == [80555, 32446], "Unexpected P40 trial profile")
    notes.append(f"{selected} with {len(ids)} fixed + {mobile} mobile products per configuration")
    if "web" in groups:
        lock = load(root / "package-lock.json")["packages"]["node_modules/three"]
        installed = load(root / "node_modules/three/package.json")
        require(installed["version"] == lock["version"] == manifest["three_version"], "Three.js version mismatch")
        notes.append("Three.js " + installed["version"])
    runs = root / ".rebuild-runs"
    pointer = runs / "native-root.txt"
    path = Path(pointer.read_text(encoding="utf-8-sig").strip()) if pointer.is_file() else runs
    if not pointer.is_file() and not runs.exists():
        path = root
    if require(path.is_absolute() and path.is_dir(), "Invalid native data directory " + str(path)):
        free = shutil.disk_usage(path).free
        reserve = int(os.environ.get("GRAYMATTER_OTHER_RESERVE_GIB", "0"))
        require(reserve >= 0, "Negative concurrent disk reserve")
        recommended = 62_000_000_000 + max(0, reserve) * 1024**3
        notes.append(f"{path} free {free / 1e9:.2f} GB, planning allowance {recommended / 1e9:.2f} GB")
        if free < recommended:
            notes.append("WARNING below README planning allowance. Runner admission is separate.")
            if space:
                failures.append("Requested planning allowance unavailable")
    return notes, failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("all", "desktop", "web", "batch"), default="all")
    parser.add_argument("--layout", choices=("trial-p40-gst", "trial-p40-gst-multi"), default="trial-p40-gst")
    parser.add_argument("--sample", action="store_true", help="Also require a nonempty built-in 787 file")
    parser.add_argument("--faro", action="store_true", help="Also require the FARO asset for default and older layouts")
    parser.add_argument("--require-space", action="store_true", help="Require the README planning allowance")
    args = parser.parse_args()
    try:
        notes, failures = check(ROOT, args.mode, args.sample, args.require_space, args.layout, args.faro)
    except (KeyError, ValueError, OSError, SyntaxError, TypeError, struct.error) as exc:
        print("FAIL", exc)
        return 1
    print(*notes, sep="\n")
    for failure in failures:
        print("FAIL", failure)
    print("FAIL" if failures else "PASS", args.mode, "offline inventory only")
    return int(bool(failures))


if __name__ == "__main__":
    sys.exit(main())
