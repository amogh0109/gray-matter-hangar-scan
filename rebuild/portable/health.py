"""Check extracted dependencies, real CUDA device, data volume and assembly."""
from importlib.metadata import version
from pathlib import Path
import json
import os
import shutil
import sys


def main():
    import argparse
    cli=argparse.ArgumentParser()
    cli.add_argument("--depth-noise-profile",default="legacy")
    args=cli.parse_args()
    os.environ["GRAYMATTER_LAYOUT"]="trial-p40-gst"
    from rebuild import split_storage as split,runner, desktop, mobile, mobile_physics, mobile_scan, robot_camera, web
    from rebuild.native import sensor_settings, concurrent_reserve, MIN_FREE
    from rebuild.native_stream import disk_limit, phase_bytes
    from rebuild.native_sensor import wp, DEVICE, index_check
    from rebuild.scene_layout import stations
    from rebuild.display import meshes, guides
    import ipctk, numpy as np
    for spec in (runner.HERE/"requirements.txt").read_text().splitlines():
        name,want=spec.split("==")
        if version(name)!=want:
            raise RuntimeError(f"Unexpected {name} version")
    if not all(p.is_file() for p in web.STATIC.values()):
        raise RuntimeError("Missing viewer dependency")
    gpu=wp.get_device(DEVICE)
    if not gpu.is_cuda:
        raise RuntimeError("CUDA hardware required")
    cfg,grid,acq=sensor_settings()
    heads=len(stations())
    rays=acq["rays_per_station"]
    # Real kernel on the target GPU, including unsigned global ray offsets.
    out=wp.empty(12,dtype=wp.uint32,device=DEVICE)
    start=rays-4
    wp.launch(index_check,dim=4,inputs=[wp.int64(start),len(grid[1]),out],device=DEVICE)
    np.testing.assert_array_equal(out.numpy().reshape(-1,3)[:,2],np.arange(start,rays))
    products={k:len(meshes(k)) for k in ("rover","p40-gst")}
    layout=guides()
    if len(layout["wheels"])!=4 or not layout["acquisition"] or heads!=16:
        raise RuntimeError("Unexpected mobile or fixed configuration")
    primary=runner.storage("1/1")
    free=split.available(primary) if split.configured() else shutil.disk_usage(primary).free
    usable=free-concurrent_reserve()-runner.MAX_UPLOAD
    secondary=None
    if split.configured():
        dest,_=split.volumes(primary)
        phases,need=split.budget(rays,heads,750_000_000,runner.MAX_UPLOAD)
        secondary=dict(mode="stream" if split.streaming() else "physical",secondary_free_bytes=split.available(dest),secondary_required_bytes=need,
                       primary_including_floor_and_upload=phases,secondary_concurrent_bytes=split.extra())
    try:
        candidates=(split.capacity(primary,rays,heads,runner.MAX_UPLOAD) if secondary else
                    disk_limit(usable,rays,heads))
    except OSError:
        candidates=0  # Permit installation checks and replay. Scan admission still enforces guards.
    from rebuild.mission_report import powered_trial
    from rebuild.service_jobs import storage_ready
    with powered_trial(args.depth_noise_profile):
        config=runner.mobile_settings(runner.SAFETY,args.depth_noise_profile)
        if args.depth_noise_profile!="legacy":
            if runner.read_json(runner.HERE/"depth-envelope-v1.json")!=config:
                raise ValueError("Camera snapshot differs from active configuration")
        audit=runner.energy_preflight()
    print(json.dumps(dict(depth_model=config.get("noise_model","legacy"),range_m=config["range_m"],
        powered_budget=audit.get("mission_budget",{}).get("drive_limit_s"),
        admission=storage_ready(primary),python=sys.version.split()[0],cuda=gpu.name,model=cfg["model"],
        grid=list(map(len,grid)),heads=heads,parts=products,free_bytes=free,
        free_floor_bytes=MIN_FREE,split_750M=secondary,
        phase_bytes_750M=None if secondary else phase_bytes(rays,heads,cap=750_000_000),
        max_candidates_for_new_upload=candidates,energy_preflight=audit["status"]),indent=2))


if __name__=="__main__":
    main()
