"""Release 08 full P40 sweeps. No planner, evaluation, CAD-derived samples or old inputs."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import time

from . import native, native_stream, p40_trial, scene_layout

HERE=Path(__file__).resolve().parent
LAYOUT=p40_trial.R08_LAYOUT
IDS=p40_trial.R08_IDS
SEED=42017


def digest(path):
    with Path(path).open("rb") as f:
        return hashlib.file_digest(f,"sha256").hexdigest()


def save(path,obj):
    tmp=path.with_suffix(".tmp")
    with tmp.open("x",encoding="utf8") as f:
        json.dump(obj,f,allow_nan=False,indent=2)
    tmp.rename(path)


def require(ok,message):
    if not ok:
        raise ValueError(message)


def identity():
    paths=[HERE/(s+".py") for s in ("r08_capture","native","native_stream","native_buffers","native_sensor",
        "engine_contacts","engine_scene","engine_registration","mobile_clearance","scene_layout","p40_trial")]
    paths.extend(scene_layout.ROOT/name for name in (LAYOUT+".json","p40-used.json","p40_mesh.py","p40_gst.py","p40_gst_checks.py"))
    paths.append(native.HANGAR)
    return {p.relative_to(HERE.parent).as_posix():digest(p) for p in paths}


def prepare(folder,sequence):
    require(sequence in (0,1),"Only two preselected exposures")
    os.environ.update(GRAYMATTER_LAYOUT=LAYOUT,GRAYMATTER_CUDA_BUFFERS="2")
    config,grid,meta=native.sensor_settings()
    heads=scene_layout.stations()
    require(tuple(s["id"] for s in heads)==IDS and all(not s["inverted"] for s in heads),"Wrong installation")
    require(tuple(map(len,grid))==(80555,32446) and meta["support_check"]=="physics-seating.json","Not native GST")
    rays=meta["rays_per_station"]
    native_stream.admission(folder,rays,len(heads))
    free=shutil.disk_usage(folder).free
    reserve=native.MIN_FREE+native.concurrent_reserve()
    capacity=native_stream.disk_limit(free-native.concurrent_reserve(),rays,len(heads))
    p=config["power"]
    seconds=(sequence+1)*meta["sample_time_estimate_s"]
    bound=meta["peak_energy_bound_wh"]*(sequence+1)
    require(seconds<=p["typical_runtime_s"] and bound<=p["capacity_wh"],"Pack ceiling exceeded")
    return dict(layout=LAYOUT,ids=list(IDS),seed=SEED,sequence=sequence,
                profile="1/1",grid=meta["physical_grid"],rays=rays*len(heads),
                free_bytes=free,required_bytes=native_stream.required_bytes(rays,len(heads))+reserve,
                capacity=capacity,reserve_bytes=reserve,acquisition_window_s=seconds,
                peak_acquisition_bound_wh_per_head=bound,capacity_wh_per_head=p["capacity_wh"],
                limitation="Acquisition only, common powered interval. No field dispatch or recharge credit.")


def capture(source,out,sequence,progress=print,check_only=False):
    source=Path(source).resolve()
    out=Path(out).resolve()
    out.mkdir(parents=True,exist_ok=False)
    start=time.perf_counter()
    def log(msg):
        line=f"{time.perf_counter()-start:.2f}s {msg}"
        with (out/"progress.log").open("a",encoding="utf8") as f:
            f.write(line+"\n")
        progress(line)
    info=prepare(out,sequence)
    info.update(start=datetime.now(timezone.utc).isoformat(),source_hashes=identity(),
                upload_sha256=digest(source),check_only=check_only)
    save(out/"request.json",info)
    log(f"{len(IDS)} native heads. Free {info['free_bytes']:,}, required {info['required_bytes']:,} bytes")
    if check_only:
        model=native.scene(source,native.rig(scene_layout.stations(),SEED),p40_trial.provider(LAYOUT))
        audit=p40_trial.inspect(model,native.contacts(model),LAYOUT,len(IDS))
        save(out/"physics-seating.json",audit)
        require(audit['verified'] and not audit['collisions'],"Placement failed")
        log(f"Seats verified: {len(audit['planned_seating'])}, collisions: {len(audit['collisions'])}")
        return audit
    import warp as wp
    wp.config.kernel_cache_dir=str(Path(os.environ["TEMP"])/"r08-warp")
    r=native.run_native(source,out,log,SEED,sequence=sequence)
    require(r["installed_ids"]==list(IDS) and r["acquisition"]["verified_seats"]==45 and
            not r["collisions"] and r["points"]==sum(s["points"] for s in r["stations"]),"Run mismatch")
    require(digest(source)==info["upload_sha256"] and identity()==info["source_hashes"],"Scene or acquisition source changed")
    files=["scan.ply","run.json","physics-seating.json","evidence/mobile_support.npz"]
    files.extend(f"evidence/S{sid:02}.{ext}" for sid in IDS for ext in ("npz","bin"))
    hashes={k:digest(out/k) for k in files}
    save(out/"fixed-stage.json",dict(profile="1/1",fixed_processing_wall_s=time.perf_counter()-start,
          sha256=hashes,request_sha256=digest(out/"request.json")))
    log(f"Sealed {r['points']:,} measured points")
    return r


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("source",type=Path)
    ap.add_argument("out",type=Path)
    ap.add_argument("--sequence",type=int,choices=[0,1],default=0)
    ap.add_argument("--check",action="store_true")
    args=ap.parse_args()
    capture(args.source,args.out,args.sequence,lambda msg:print(msg,flush=True),args.check)
