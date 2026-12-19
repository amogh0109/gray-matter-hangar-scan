"""Local ZIP64 export without copying point clouds into a second on-disk archive."""
import json
import re
import shutil
from zipfile import ZipFile,ZIP_STORED
from . import split_storage as split
from .runner import HERE,ROOT,artifacts,read_json,digest,FRAME_NAME


def timing(folder):
    scan=read_json(folder/"run.json")
    acq=scan.get("acquisition",{})
    report=read_json(folder/"summary.json")
    drive=report.get("mobile_duration_s")
    sweep=acq.get("sample_time_estimate_s")
    delay=report.get("powered_delay")
    budget=read_json(folder/"energy.json").get("mission_budget") if report.get("energy_sha256") else None
    return dict(powered_delay=delay,accounted_powered_s=budget["accounted_powered_s"] if budget else None,
                status="Engineering estimate. No time to full coverage established.",
                fixed_heads=len(scan.get("stations",[])),parallel_fixed_s_estimate=sweep,
                fixed_mode=acq.get("mode"),fixed_sps_estimate=acq.get("rate_assumption_sps"),
                energy_estimate_wh_per_head=acq.get("sample_energy_estimate_wh_per_station"),
                energy_peak_bound_wh_per_head=acq.get("peak_energy_bound_wh"),
                fixed_pack=acq.get("batteries"),mobile_simulated_s=drive,
                sequential_estimate_s=round(sweep+drive,4) if sweep is not None and drive is not None else None,
                rover_reference=read_json(HERE/"mobile_config.json")["power"],
                limitations=["Assumes simultaneous fixed heads followed by mobile execution.",
                             "Sequential scan plus drive excludes setup and processing. Powered total separately includes timed allowances when available.",
                             "Precharged packs only. No charger cycle, measured load curve or validated rover state of charge."])


def entries(folder):
    scan=read_json(folder/"run.json")
    if scan.get("profile")!="1/1" or not scan["stations"]:
        raise ValueError("Export requires a complete full-grid survey")
    if not (folder/"summary.json").is_file():
        raise ValueError("Export available after completion")
    names=list(artifacts(scan))
    for name in ("summary.json","request.json","instrument.json","safety-sensors.json","energy.json","mission.json","planner/run.json","proposal.json","mobile.json",
                 "mobile-physics-seating.json","mobile-physics-motion.bin","mobile_map.npz","mobile.ply","merged.ply",
                 "mobile_evidence.npz","fusion.json","display.bin","mobile.bin","camera/index.json",
                 "camera/latest.jpg","camera/latest.json","bundle-check.json","http-check.json"):
        if split.output(folder,name).is_file():
            names.append(name)
    if (folder/"camera/index.json").is_file():
        for entry in read_json(folder/"camera/index.json")["frames"]:
            if not re.fullmatch(FRAME_NAME,entry["file"]):
                raise ValueError("Unexpected camera frame name")
            names.append("camera/"+entry["file"])
    if (folder/"fusion.json").is_file():
        for entry in read_json(folder/"fusion.json")["frames"]:
            if "depth_file" in entry:
                name=entry["depth_file"]
                if not re.fullmatch(r"depth/[A-Za-z0-9_-]+\.npy",name):
                    raise ValueError("Unexpected depth name")
                names.append(name)
    root=folder.resolve()
    paths={name:split.output(folder,name) for name in names}
    if split.enabled(folder) and (folder/"fusion.json").is_file() and "merged.ply" not in paths:
        raise ValueError("Missing external merged cloud")
    for name,file in paths.items():
        external=name=="merged.ply" and split.enabled(folder)
        if not file.is_file() or file.is_symlink() or not (external or file.resolve().is_relative_to(root)):
            raise ValueError("Invalid export artifact")
    paths["configuration/mobile_config.json"]=HERE/"mobile_config.json"
    if scan["model"]=="Leica ScanStation P40":
        sensor=ROOT/"research/industrial/p40-used.json"
        if digest(sensor)!=scan["acquisition"]["sensor_sha256"]:
            raise ValueError("Recorded P40 configuration differs from current file")
    else:
        sensor=HERE/"sensors.json"
    paths["configuration/"+sensor.name]=sensor
    return paths


def stream(target,folder,paths):
    with ZipFile(target,"w",compression=ZIP_STORED,allowZip64=True) as archive:
        archive.writestr("timing.json",json.dumps(timing(folder),indent=2))
        archive.writestr("README.txt","Local engineering replay and measurement evidence. Extract on a large volume. "
                         "Open this directory via python -m rebuild.app --replay DIRECTORY in the corresponding project. "
                         "Configuration references are supplied at export. Sensor positions in run.json are estimates. "
                         "No scene STL, scoring outputs, or redistributed product meshes are included.")
        for name,path in paths.items():
            with path.open("rb") as src,archive.open(name,"w",force_zip64=path.stat().st_size>=2**31) as dst:
                shutil.copyfileobj(src,dst,length=1024**2)
