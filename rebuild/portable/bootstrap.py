"""Install and run the extracted Windows package. No source checkout required."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[2]
PY = ROOT / ".venv" / "Scripts" / "python.exe"
HANGAR = "cb89b50e0e96f290c0e971c1e5ae00c18b4b4fd3ed5c4d58014fffac062ab006"
SAMPLE = "cb5801c67d1f62e6613a1ff15d5ea2f5dca1973844ff40ac70bd8271c1eb5711"


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def verify():
    if sys.version_info[:2] != (3, 11) or sys.maxsize < 2**32 or sys.platform != "win32":
        raise SystemExit("Install 64-bit CPython 3.11 on Windows first.")
    for name, expected in json.loads((ROOT / "files.json").read_text()).items():
        file = ROOT / name
        if not file.resolve().is_relative_to(ROOT) or not file.is_file() or sha(file) != expected:
            raise SystemExit(f"Package file missing or modified: {name}")


def provision(source, name, expected):
    dest = ROOT / "public" / "models" / name
    if dest.exists():
        if sha(dest) != expected:
            raise SystemExit(f"{name} differs. Use a fresh package folder.")
        return
    if not source or not source.is_file() or sha(source) != expected:
        raise SystemExit(f"Missing or mismatched {name}. Supply the original organizer file.")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with source.open("rb") as src, dest.open("xb") as dst:
        shutil.copyfileobj(src, dst)
    if sha(dest) != expected:
        raise SystemExit(f"Copy failed verification: {name}")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("action", choices=("install", "check", "web", "desktop", "smoke", "upload", "private"))
    cli.add_argument("--hangar", type=Path)
    cli.add_argument("--sample", type=Path)
    cli.add_argument("--wheels", type=Path)
    cli.add_argument("--mobile-profile",choices=("rbkairos-safety-d435f","rbkairos-reference-d435"),
                     default="rbkairos-safety-d435f")
    cli.add_argument("--depth-noise-profile",choices=("legacy","d435f-envelope-v1"),default="legacy")
    cli.add_argument("--port", type=int)
    cli.add_argument("--origin",help="Private backend only. Exact HTTPS proxy origin")
    cli.add_argument("--object", type=Path)
    cli.add_argument("--replay", type=Path)
    cli.add_argument("--snapshot", type=Path)
    cli.add_argument("--view", default="home")
    cli.add_argument("--at", type=float, default=0)
    args = cli.parse_args()
    verify()
    if args.depth_noise_profile!="legacy":
        if args.mobile_profile!="rbkairos-safety-d435f":
            cli.error("Envelope requires the Safety camera")
        os.environ["GRAYMATTER_SAFETY_TRIAL"]="1"
    cache = ROOT / ".rebuild-runs" / "solution-lab-temp"
    cache.mkdir(parents=True, exist_ok=True)
    for k in ("PYTHONPATH","PYTHONHOME","GRAYMATTER_LAYOUT","GRAYMATTER_DEPTH_CAMERA"):
        os.environ.pop(k,None)
    os.environ.update(TEMP=str(cache), TMP=str(cache), TMPDIR=str(cache),
        CUDA_CACHE_PATH=str(cache/"cuda"), WARP_CACHE_PATH=str(cache/"warp"),
        XDG_CACHE_HOME=str(cache/"xdg"), PIP_CACHE_DIR=str(cache/"pip"),
        PIP_DISABLE_PIP_VERSION_CHECK="1", PYTHONNOUSERSITE="1",
        PYTHONDONTWRITEBYTECODE="1", PYTHONUTF8="1", PYGAME_HIDE_SUPPORT_PROMPT="1",
        OPENBLAS_NUM_THREADS="1", GRAYMATTER_CUDA_BUFFERS="2")
    tempfile.tempdir = str(cache)
    if (ROOT/".rebuild-runs/native-root.txt").exists():
        raise SystemExit("Use an isolated extraction, without a storage redirect.")
    provision(args.hangar, "Hangar_model.stl", HANGAR)
    if args.sample:
        provision(args.sample, "b787_10.stl", SAMPLE)
    def call(*cmd):
        subprocess.run(cmd, cwd=ROOT, check=True)
    if args.action == "install":
        if not PY.is_file():
            call(sys.executable,"-I","-B","-m","venv",ROOT/".venv")
        extra = ["--no-index","--find-links",args.wheels.resolve()] if args.wheels else []
        call(PY,"-I","-B","-m","pip","--isolated","install","--disable-pip-version-check",
             "--no-cache-dir","--no-compile","--only-binary=:all:","--require-hashes",
             *extra,"-r","rebuild/portable/win311.lock")
    if not PY.is_file():
        raise SystemExit("Run install first.")
    python = [PY,"-B","-u","-m"]
    if args.action in ("install","check"):
        call(*python,"pip","check")
        call(*python,"rebuild.portable.health","--depth-noise-profile",args.depth_noise_profile)
    elif args.action=="private":
        extra=["--origin",args.origin] if args.origin else []
        call(*python,"rebuild.private_service","--port",str(args.port or 5188),"--depth-noise-profile",args.depth_noise_profile,*extra)
    elif args.action in ("smoke","upload"):
        if args.action=="upload" and not args.object:
            cli.error("upload requires --object path/to/world.stl")
        extra = ["--object",args.object.resolve()] if args.action=="upload" else []
        call(*python,"rebuild.portable.smoke","--mobile-profile",args.mobile_profile,"--depth-noise-profile",args.depth_noise_profile,*extra)
    else:
        extra = ["--web","--port",str(args.port or 5187)] if args.action=="web" else [
            "--view",args.view,"--at",str(args.at)]
        if args.replay:
            extra.extend(["--replay",args.replay.resolve()])
        if args.snapshot:
            extra.extend(["--snapshot",args.snapshot.resolve()])
        call(*python,"rebuild.app","--layout","trial-p40-gst","--profile","1/1","--mobile-profile",args.mobile_profile,"--depth-noise-profile",args.depth_noise_profile,*extra)


if __name__ == "__main__":
    main()
