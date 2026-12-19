"""One-way orchestration. No scene or source mesh is passed into planning."""
from pathlib import Path
import json
import hashlib
import re
import math
import shutil
import struct
import time
import os
import subprocess
import sys

import numpy as np
from plyfile import PlyData

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
RUNS = ROOT / ".rebuild-runs"
MODELS = ROOT / "public" / "models"
AIRCRAFT = MODELS / "b787_10.stl"
HANGAR = MODELS / "Hangar_model.stl"
MAX_UPLOAD = 32 * 1024**2
PROFILES = ("preview","medium","1/32","1/20","1/16","1/1")
FRAME_NAME = r"frame-[0-9]+-[0-9]+us\.jpg"


from . import split_storage as split
from .mobile_profiles import REFERENCE, SAFETY
MOBILE_PROFILES=(SAFETY,REFERENCE)


DEPTH_PROFILES=("legacy","d435f-envelope-v1")


def depth_fields(selection):
    if selection not in DEPTH_PROFILES:
        raise ValueError("Unknown depth noise profile")
    return {} if selection=="legacy" else {"depth_noise_profile":selection}


def mobile_settings(key,selection="legacy"):
    from .mobile_scan_sensor import from_report
    if key not in MOBILE_PROFILES:
        raise ValueError("Unknown mobile profile")
    return from_report({"mobile_profile":key,**depth_fields(selection)},replay=True)


SAFETY_FILE=ROOT/"research/industrial/gst-audit-2026-12-17/safety-sensors-v2.json"


def validate_mobile(scan,report):
    from .mobile_profiles import describe
    key=scan.get("mobile_profile",REFERENCE)
    if report.get("mobile_profile",REFERENCE)!=key:
        raise ValueError("Rover configuration mismatch")
    if key==SAFETY:
        hardware=report["mobile_hardware"]
        config=read_json(SAFETY_FILE)
        if (hardware!=describe(key) or hardware["camera"]!=mobile_settings(key)["variant"] or
            hardware["offer"]!=config["offer"]["variant"] or
            hardware["camera_article"]!=config["sensors"][1]["article"] or
            config["sensor_total"]>20):
            raise ValueError("Safety sensor article, geometry or offer changed")


def record_profile(out,key,selection="legacy"):
    # Seal selection before registration handoff. Never rewrite a resumed stage.
    scan=read_json(out/"run.json")
    if scan.get("mobile_profile",key)!=key:
        raise ValueError("Acquisition and requested mobile profiles differ")
    mobile_settings(key,selection)
    if scan.get("depth_noise_profile",selection)!=selection:
        raise ValueError("Unexpected recorded depth profile")
    scan.update(mobile_profile=key,**depth_fields(selection))
    path=out/"profile.tmp"
    path.write_text(json.dumps(scan,allow_nan=False,indent=2),encoding="utf8")
    path.replace(out/"run.json")


def storage(profile):
    """Optional project-local pointer to a dedicated full-resolution data volume."""
    if profile=="1/1" and split.PRIMARY_ENV in os.environ:
        return split.primary(RUNS)
    config = RUNS/"native-root.txt"
    if profile=="1/1" and config.is_file():
        path = Path(config.read_text(encoding="utf-8-sig").strip())
        if not path.is_absolute() or not path.is_dir():
            raise OSError("Native data directory is unavailable")
        return path
    return RUNS


def local_cache():
    """Keep native workers and CUDA caches on the configured data volume."""
    import tempfile
    folder=(RUNS if split.PRIMARY_ENV in os.environ else storage("1/1"))/"solution-lab-temp"
    folder.mkdir(exist_ok=True,parents=True)
    for key,sub in (("WARP_CACHE_PATH","warp"),("CUDA_CACHE_PATH","cuda")):
        (folder/sub).mkdir(exist_ok=True)
        os.environ[key]=str(folder/sub)
    os.environ.update(TEMP=str(folder),TMP=str(folder),PYTHONDONTWRITEBYTECODE="1")
    tempfile.tempdir=str(folder)
    sys.dont_write_bytecode=True
    return folder


def check_space(directory, profile, upload=0):
    from .engine import profile_settings
    from .hardware import sensor_config
    if profile=="1/1":
        from .native import sensor_settings
        _,_,settings=sensor_settings()
        from .scene_layout import stations
        from .native_stream import admission
        admission(directory,settings["rays_per_station"],len(stations()),upload)
        return
    _, settings = profile_settings(sensor_config(), profile)
    # Budget for range, retained index, XYZ, capped display and reports.
    reserve = 384 if profile in ("preview","medium") else 640
    required = 24 * 9 * settings["rays_per_station"] + upload + reserve * 1024**2
    if shutil.disk_usage(directory).free < required:
        raise OSError(f"Need {math.ceil(required / 1024**2)} MiB free for {profile} including a {reserve} MiB reserve.")


def isolated_run(source, out, progress, *, profile="preview", stage=None, mobile_profile=REFERENCE, depth_noise_profile="legacy"):
    """Isolate native allocations and reload current acquisition code on every request."""
    cmd = [sys.executable, "-u", "-m", "rebuild.app", "--scan", str(source.resolve()),
           "--out", str(out.resolve()), "--profile", profile, "--mobile-profile",mobile_profile,
           "--depth-noise-profile",depth_noise_profile]
    if stage is not None:
        cmd.extend(["--resume-stage",str(stage.resolve())])
    env = dict(os.environ, PYTHONIOENCODING="utf-8", OPENBLAS_NUM_THREADS="1", PYGAME_HIDE_SUPPORT_PROMPT="1")
    last = "Worker exited without a report"
    with subprocess.Popen(cmd, cwd=ROOT, env=env, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, encoding="utf-8", errors="replace") as job:
        for line in job.stdout:
            if line.strip():
                last = line.strip()
                progress(last)
        if job.wait() or not (out/"summary.json").is_file():
            if profile=="1/1":
                split.cleanup(out)
            raise RuntimeError(last)


def check_source(source):
    if source.suffix.lower() != ".stl":
        raise ValueError("Choose an STL file.")
    size = source.stat().st_size
    if not 15 < size <= MAX_UPLOAD:
        raise ValueError("STL must be nonempty and at most 32 MiB.")
    with source.open("rb") as stream:
        header = stream.read(84)
    binary = len(header) == 84 and size > 84 and 84 + 50 * struct.unpack_from("<I", header, 80)[0] == size
    if not binary and not header.lstrip().lower().startswith(b"solid"):
        raise ValueError("Invalid STL header or truncated file.")


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def cloud_layout(path):
    """Check the contract, then release the file mapping before the first large read."""
    if isinstance(path,split.merged.Cloud):
        return path.layout
    ply=PlyData.read(str(path),mmap="r")
    points=ply["vertex"].data
    if (ply.byte_order!="<" or ply.text or points.dtype.names!=("x","y","z")
            or points.itemsize!=12 or any(points.dtype[k]!=np.dtype("<f4") for k in "xyz")):
        raise ValueError("Expected binary little-endian XYZ float32 measurements.")
    n=len(points)
    offset=path.stat().st_size-12*n
    with path.open("rb") as stream:
        if not 0<offset<65536 or not stream.read(offset).rstrip().endswith(b"end_header"):
            raise ValueError("Invalid PLY byte count")
    return n,offset


def read_cloud(path, limit=350_000):
    n,offset=cloud_layout(path)
    stride=max(1,math.ceil(n/limit))
    xyz=np.empty(((n+stride-1)//stride,3),dtype="<f4")
    j=0
    with path.open("rb") as stream:
        stream.seek(offset)
        for i in range(0,n,250000):
            k=min(n-i,250000)
            batch=np.frombuffer(stream.read(12*k),dtype="<f4").reshape(k,3)
            if not np.isfinite(batch).all():
                raise ValueError("Nonfinite measurement coordinates.")
            pick=batch[(-i)%stride::stride]
            xyz[j:j+len(pick)]=pick
            j+=len(pick)
    if j!=len(xyz):
        raise ValueError("Display row count mismatch")
    return n,xyz


FIXED_FILES = ("run.json","scan.ply",*(f"evidence/S{i:02}.npz" for i in range(1,10)))


def fixed_files(profile, ids=range(1,10)):
    if profile=="1/1":
        return ("run.json","scan.ply","evidence/mobile_support.npz",
                *(f"evidence/S{i:02}.{ext}" for i in ids for ext in ("npz","bin")))
    return FIXED_FILES


def artifacts(scan):
    from .p40_trial import SUPPORTED
    files=fixed_files(scan["profile"],[s["id"] for s in scan["stations"]])
    return files+("physics-seating.json",) if scan.get("layout") in SUPPORTED else files


def validate_stage(source, previous, profile):
    """Release gate, before processing. No scene fingerprint reaches the planner."""
    if previous.is_symlink() or not (previous/"fixed-stage.json").is_file():
        raise ValueError("No complete fixed stage")
    previous=previous.resolve()
    manifest = read_json(previous/"fixed-stage.json")
    scene_id = previous.with_name(previous.name+".scene.sha256")
    if not scene_id.is_file() or digest(source) != scene_id.read_text(encoding="ascii").strip():
        raise ValueError("Scene differs from fixed acquisition")
    scan=read_json(previous/"run.json")
    ids=[s["id"] for s in scan["stations"]]
    if not ids or len(set(ids))!=len(ids) or not all(type(i) is int and 1<=i<=20 and i!=10 for i in ids):
        raise ValueError("Invalid station IDs")
    if profile != manifest["profile"] or profile!=scan["profile"] or set(manifest["sha256"]) != set(artifacts(scan)):
        raise ValueError("Incorrect fixed profile or incomplete manifest")
    for name in artifacts(scan):
        item = previous/name
        if item.is_symlink() or not item.resolve().is_relative_to(previous.resolve()) or digest(item) != manifest["sha256"][name]:
            raise ValueError("Fixed observation changed: "+name)
    scan = read_json(previous/"run.json")
    if scan["profile"] != profile or scan["collisions"] or not scan["stations"]:
        raise ValueError("Need a complete collision-free fixed stage")
    return manifest


def run(source, out, progress=print, *, profile="preview", fixed_only=False, mobile_profile=REFERENCE, depth_noise_profile="legacy"):
    from . import engine
    if profile not in PROFILES:
        raise ValueError("Unsupported profile")
    mobile_settings(mobile_profile,depth_noise_profile)
    if depth_noise_profile!="legacy" and profile!="1/1":
        raise ValueError("Envelope requires full native acquisition")
    source, out = Path(source).resolve(), Path(out).resolve()
    check_source(source)
    if out.exists() and any(out.iterdir()):
        raise FileExistsError("Select a fresh output directory.")
    out.mkdir(parents=True, exist_ok=True)
    check_space(out, profile)
    if profile=="1/1" and mobile_profile==SAFETY:
        from .scene_layout import name
        if name()=="trial-p40-gst":
            from .mission_report import powered_trial
            with powered_trial(depth_noise_profile):
                energy_preflight()
        elif depth_noise_profile!="legacy":
            raise ValueError("Envelope trial requires the supported P40 GST layout")
    if fixed_only:
        with out.with_name(out.name+".scene.sha256").open("x",encoding="ascii") as f:
            f.write(digest(source))
    start = time.monotonic()
    progress("Acquiring range observations in MuJoCo")
    try:
        engine.run_scan(source, out, progress=progress, profile=profile)
    except ValueError:
        if not (out / "run.json").exists() or not read_json(out / "run.json").get("collisions"):
            raise
        record_profile(out,mobile_profile,depth_noise_profile)
        scan = read_json(out / "run.json")
        summary = dict(**depth_fields(depth_noise_profile),mobile_profile=mobile_profile,scan=scan["status"], mobile="Skipped after placement collision",
                       points=0, displayed=0, stopped=True, duration_s=0,
                       processing_wall_s=round(time.monotonic() - start, 3))
        (out / "summary.json").write_text(json.dumps(summary), encoding="utf-8")
        return summary
    record_profile(out,mobile_profile,depth_noise_profile)
    if fixed_only:
        read_cloud(out/"scan.ply")[1].tofile(out/"display.bin")
        manifest = dict(**depth_fields(depth_noise_profile),profile=profile, fixed_processing_wall_s=round(time.monotonic()-start,3),
                        sha256={name:digest(out/name) for name in artifacts(read_json(out/"run.json"))})
        temp = out/"fixed-stage.tmp"
        temp.write_text(json.dumps(manifest,indent=2),encoding="utf-8")
        temp.replace(out/"fixed-stage.json")
        return manifest
    return finish(source, out, progress, start)


def energy_preflight():
    from .energy import preflight
    report=preflight()
    if (report.get("status") not in {"HOLD_UNVERIFIED","READY"} or report.get("mode")!="preflight"
        or not report.get("engineering_simulation_only") or report.get("actuation_authorized") is not False):
        raise ValueError("Energy preflight failed. Check configuration and pack limits.")
    return report


def save_energy(out,summary):
    """One simulated mission. No charging or physical actuation API."""
    from .energy import audit
    report=audit(out,missions=1)
    if report.get("mode")!="post_run" or report.get("actuation_authorized") is not False:
        raise ValueError("Invalid energy evidence")
    with (out/"energy.json").open("x",encoding="utf8") as fp:
        json.dump(report,fp,indent=2,allow_nan=False)
    summary.update(energy_sha256=digest(out/"energy.json"),energy_status=report["status"],
                   engineering_simulation_only=True,actuation_authorized=False)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def verify_outputs(out, summary, *, save_display=False):
    """Check independent products before exposing downloads. Older fixed-only runs remain readable."""
    camera = out / "camera"
    if camera.exists():
        archive=read_json(camera/"index.json")
        scan=read_json(out/"run.json")
        if "mobile_profile" in scan:
            key=scan["mobile_profile"]
            if archive.get("mobile_profile")!=key or archive.get("variant")!=mobile_settings(key)["variant"]:
                raise ValueError("Onboard camera metadata mismatch")
            summary["camera_sha256"]=digest(camera/"index.json")
        frames = archive["frames"]
        previous = -1
        for item in frames:
            name, t = item["file"], item["t"]
            if not re.fullmatch(FRAME_NAME, name) or not math.isfinite(t) or t < 0 or t <= previous:
                raise ValueError("Invalid camera timeline")
            if (camera/name).stat().st_size < 4:
                raise ValueError("Truncated onboard frame")
            previous = t
        summary["camera_frames"] = len(frames)
    if any(split.output(out,n).exists() for n in ("fusion.json","mobile.ply","merged.ply")):
        fusion = read_json(out/"fusion.json")
        scan=read_json(out/"run.json")
        if "mobile_profile" in scan:
            key=scan["mobile_profile"]
            from .mission_report import check_depth
            expected=check_depth(scan,fusion,summary)
            if fusion.get("mobile_profile")!=key or fusion.get("sensor_config")!=expected or fusion["sensor"]!=expected["model"]:
                raise ValueError("Mobile camera configuration disagrees with requested profile")
            summary["fusion_sha256"]=digest(out/"fusion.json")
        for product in ("mobile", "merged"):
            path = split.output(out,product+".ply")
            count, xyz = read_cloud(path, limit=150_000)
            if count != fusion[product+"_points"] or fusion["fixed_points"] != summary["points"]:
                raise ValueError("Fusion count disagrees with PLY")
            summary[product+"_points"] = count
            summary[product+"_sha256"] = digest(path)
            if isinstance(path,split.merged.Cloud):
                if path.digest!=summary["merged_sha256"]:
                    raise ValueError("Streamed PLY hash mismatch")
                summary["merged_index_sha256"]=path.index_digest
            if product == "mobile":
                if save_display:
                    xyz.tofile(out/"mobile.bin")
                else:
                    np.testing.assert_array_equal(np.fromfile(out/"mobile.bin","<f4"),xyz.ravel())
                summary["mobile_displayed"] = len(xyz)
        if summary["merged_points"] != summary["points"] + summary["mobile_points"]:
            raise ValueError("Merged PLY did not retain both measurement sets")
        for name in ("scan.ply","mobile.ply","merged.ply","mobile_evidence.npz"):
            actual={"mobile.ply":summary["mobile_sha256"],"merged.ply":summary["merged_sha256"]}.get(name)
            if fusion["sha256"][name] != (actual or digest(out/name)):
                raise ValueError(f"Fusion hash disagrees with {name}")


def finish(source, out, progress, start, refreshed_from=None, stage=None):
    handoff_started=time.monotonic()
    from . import mobile
    scan = read_json(out / "run.json")
    cloud = out / "scan.ply"
    from .scene_layout import stations
    layout=scan.get("layout","raised-nine")
    config=stations(layout)
    from .p40_trial import SUPPORTED
    if layout in SUPPORTED:
        seats=read_json(out/"physics-seating.json")
        if not seats["verified"] or len(seats["planned_seating"])!=48 or seats["collisions"]:
            raise ValueError("Unverified static support seating")
        from . import mobile_physics
        if layout not in mobile_physics.GST_LAYOUTS:
            raise ValueError("Rover GST support collision and clearance integration is required")
        spec=ROOT/"research/industrial/p40-used.json"
        if digest(spec)!=scan["acquisition"]["sensor_sha256"]:
            raise ValueError("Instrument evidence no longer matches the captured configuration")
        instrument=read_json(spec)
        instrument.update(layout=layout,mount=scan["acquisition"]["mount"],
                          source_config_sha256=digest(spec))
        with (out/"instrument.json").open("x",encoding="utf8") as stream:
            json.dump(instrument,stream,indent=2)
    if {s["id"]:bool(s["inverted"]) for s in scan["stations"]}!={s["id"]:s["inverted"] for s in config} or len(config)!=len(scan["stations"]):
        raise ValueError("Registered station IDs or orientation disagree with the installation")
    os.environ["GRAYMATTER_LAYOUT"]=layout
    count, preview = read_cloud(cloud)
    if count != scan["points"]:
        raise ValueError("Measurement count disagrees with run.json.")
    if scan["profile"]=="1/1":
        from .native_stream import drive_guard
        if split.configured()!=split.enabled(out):
            raise OSError("Native job storage configuration changed")
        drive_guard(out,cloud.stat().st_size)
    fixed_hash = digest(cloud)
    preview.tofile(out / "display.bin")
    planning_started=time.monotonic()
    progress("Planning from the stitched measurements")
    if scan["profile"]=="1/1":
        from .planning_gate import propose
        propose(cloud,scan,out)
    else:
        mobile.plan(cloud,out)
    shutil.copyfile(out/"mobile.json", out/"proposal.json")
    progress("Executing mobile exploration in MuJoCo")
    choice=scan.get("depth_noise_profile","legacy")
    from .mission_report import powered_trial
    delay=None
    if choice!="legacy":
        # Debit actual non-acquisition processing, never virtual raycasting wall time.
        delay=dict(postprocessing_s=max(0.,scan["processing_wall_s"]-scan["acquisition_wall_s"]),
                   handoff_s=planning_started-handoff_started,planning_s=time.monotonic()-planning_started)
    with powered_trial(choice,sum(delay.values()) if delay else 0.):
        if delay:
            delay.update(declared_s=float(os.environ["GRAYMATTER_POWERED_DELAY_S"])-sum(delay.values()),
                         total_s=float(os.environ["GRAYMATTER_POWERED_DELAY_S"]))
            energy_preflight()
        mobile.execute(source, out)
    report = read_json(out / "mobile.json")
    validate_mobile(scan,report)
    if scan.get("mobile_profile")==SAFETY:
        shutil.copyfile(SAFETY_FILE,out/"safety-sensors.json")
    if "sweep" in report:
        from .verify_bundle import verify_trace
        verify_trace(out,report)
    if digest(cloud) != fixed_hash:
        raise ValueError("Fixed observations changed during exploration")
    summary = dict(mobile_profile=scan.get("mobile_profile",REFERENCE),run_sha256=digest(out/"run.json"),
                   scan=scan["status"], profile=scan["profile"], mobile=report["status"], points=count,
                   displayed=len(preview), duration_s=scan["duration_s"], fixed_sha256=fixed_hash,
                   mobile_duration_s=report.get("duration_s"))
    if delay:
        summary["powered_delay"]=delay
    if (out/"safety-sensors.json").is_file():
        summary["safety_sha256"]=digest(out/"safety-sensors.json")
    summary["motion_sha256"]=digest(out/"mobile.json")
    if (out/"instrument.json").is_file():
        summary["instrument_sha256"]=digest(out/"instrument.json")
    if (out/"mobile-physics-motion.bin").is_file():
        summary["physics_sha256"]=digest(out/"mobile-physics-motion.bin")
    verify_outputs(out, summary, save_display=True)
    if layout=="trial-p40-gst" and summary["mobile_profile"]==SAFETY and summary.get("physics_sha256"):
        save_energy(out,summary)
        from .mission_report import seal
        seal(out,summary)
    summary["processing_wall_s"] = round(time.monotonic() - start, 3)
    if stage is not None:
        for name in artifacts(scan):
            if digest(out/name)!=stage["sha256"][name]:
                raise ValueError("Fixed evidence modified during execution")
        summary["fixed_stage"] = refreshed_from.name
        summary["fixed_processing_wall_s"] = stage["fixed_processing_wall_s"]
        summary["resume_processing_wall_s"] = summary["processing_wall_s"]
        summary["processing_wall_s"] = round(summary["fixed_processing_wall_s"] + summary["resume_processing_wall_s"],3)
    elif refreshed_from:
        summary["motion_refreshed_from"] = refreshed_from.name
    temp = out/"summary.tmp"
    temp.write_text(json.dumps(summary, indent=2, allow_nan=False), encoding="utf-8")
    temp.replace(out/"summary.json")
    progress(f"Complete · {summary.get('merged_points', count):,} points")
    return summary


def refresh_motion(source, previous, out, progress=print, *, staged_profile=None):
    """Explicit local replay only. Preserve previous logs and reuse immutable observations."""
    start = time.monotonic()
    previous, out, source = previous.resolve(), out.resolve(), source.resolve()
    check_source(source)
    stage = None
    if staged_profile is not None:
        progress("Verifying fixed acquisition and saved observations")
        stage = validate_stage(source,previous,staged_profile)
    scan = read_json(previous / "run.json")
    if scan["collisions"] or not scan["stations"]:
        raise ValueError("A completed fixed scan is required.")
    out.mkdir(parents=True, exist_ok=False)
    reserve = 640 if stage and staged_profile not in ("preview","medium") else 384
    if scan["profile"]=="1/1":
        from .native_stream import drive_guard
        drive_guard(out,(previous/"scan.ply").stat().st_size,reserve*1024**2)
        split.bind(out)
    if shutil.disk_usage(out).free < reserve*1024**2:
        raise OSError(f"Need {reserve} MiB free for execution.")
    (out/"evidence").mkdir()
    for name in artifacts(scan):
        (out/name).hardlink_to(previous/name)
    return finish(source, out, progress, start, previous, stage)

