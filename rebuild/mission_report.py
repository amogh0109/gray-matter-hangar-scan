"""Read-only handoff and sensor receipt. Never imported by the planner."""
from contextlib import contextmanager
import math
import os
import hashlib
import json
from .runner import ROOT, digest, read_json


@contextmanager
def powered_trial(selection,extra_s=0.):
    """Run only in a single-job worker process. Restore caller policy even on failure."""
    if selection=="legacy":
        yield
        return
    flag,delay="GRAYMATTER_SAFETY_TRIAL","GRAYMATTER_POWERED_DELAY_S"
    before={k:os.environ.get(k) for k in (flag,delay)}
    supplied=float(before[delay] or 0.)
    if min(supplied,extra_s)<0 or not math.isfinite(supplied+extra_s):
        raise ValueError("Invalid powered delay")
    try:
        os.environ[flag]="1"
        if extra_s:
            os.environ[delay]=str(supplied+extra_s)
        yield
    finally:
        for key,value in before.items():
            if value is None:
                os.environ.pop(key,None)
            else:
                os.environ[key]=value


def check_depth(scan,fusion,summary):
    from .mobile_scan_sensor import from_report
    expected=from_report(scan,replay=True)
    if ("depth_noise_profile" in scan)!=("depth_noise_profile" in fusion):
        raise ValueError("Unmatched depth profile")
    if "depth_noise_profile" in scan:
        encoded=json.dumps(expected,sort_keys=True,separators=(",",":"),allow_nan=False).encode()
        hashed=hashlib.sha256(encoded).hexdigest()
        if (hashed!=digest(ROOT/"rebuild/depth-envelope-v1.json")
                or scan["profile"]!="1/1" or fusion["depth_noise_profile"]!=expected["noise_model"]
                or fusion.get("sensor_config_sha256")!=hashed
                or fusion["sensor_config"]!=expected
                or any(fusion[k]!=expected[k] for k in ("range_m","sigma_floor_m","sigma_ratio","resolution","fov_deg"))
                or fusion["assumed_dropout"]!=expected["dropout"]):
            raise ValueError("Depth configuration or digest changed")
        for frame in fusion["frames"]:
            losses=frame["depth_losses"]
            if (set(losses)!={"no_hit_or_outside","stereo","projector","stochastic","invalid_z16"}
                    or any(type(n)!=int or n<0 for n in losses.values())
                    or frame["rays"]!=1280*720 or frame["stride"]!=1
                    or frame["valid"]+sum(losses.values())!=frame["rays"]
                    or losses["projector"]!=frame["projector_excluded"]
                    or not 0<=frame["outside_fusion_gate"]<=frame["valid"]):
                raise ValueError("Depth loss accounting mismatch")
        summary.update(depth_noise_profile=expected["noise_model"],sensor_config_sha256=hashed)
    return expected


def report(out,summary):
    from .planning_gate import planner_metadata
    scan=read_json(out/"run.json")
    proposal=read_json(out/"proposal.json")
    mobile=read_json(out/"mobile.json")
    fusion=read_json(out/"fusion.json")
    cfg=check_depth(scan,fusion,{})
    if (read_json(out/"planner/run.json")!=planner_metadata(scan)
            or proposal["source_points"]!=scan["points"] or fusion["fixed_points"]!=scan["points"]
            or fusion["sensor_config"]!=cfg):
        raise ValueError("Measurement handoff mismatch")
    if "depth_noise_profile" in scan:
        budget=mobile.get("mission_budget")
        if (not mobile.get("motion_limits") or not budget
                or budget!=read_json(out/"energy.json").get("mission_budget")
                or budget["known_powered_delay_s"]!=summary["powered_delay"]["total_s"]):
            raise ValueError("Power and motion evidence missing or inconsistent")
    files=("planner/run.json","proposal.json","mobile_map.npz","evidence/mobile_support.npz",
           "run.json","instrument.json","safety-sensors.json","energy.json","mobile.json","fusion.json")
    acquisition=scan["acquisition"]
    return dict(schema="safety-mission-v1",mobile_profile=scan["mobile_profile"],
        depth_noise_profile=scan.get("depth_noise_profile","legacy"),
        sensor_config_sha256=fusion.get("sensor_config_sha256"),camera=cfg,
        fixed=dict(ids=[s["id"] for s in scan["stations"]],configuration="instrument.json",
                   capture={k:acquisition[k] for k in ("mode","physical_grid","stride","noise","mount",
                            "range_m","rate_assumption_sps","sample_time_estimate_s")}),
        navigation=read_json(ROOT/"rebuild/mobile_config.json")["sensors"][1:],
        powered_delay=summary.get("powered_delay"),hardware="safety-sensors.json",battery="energy.json",simulation_only=True,
        planning=dict(source_points=proposal["source_points"],initial_goals=len(proposal["stops"]),
                      inputs=["scan.ply","planner/run.json"],fixed_sha256=summary["fixed_sha256"],
                      reached=len(mobile.get("visited",[])),revisions=len(mobile.get("replans",[]))),
        evidence={name:digest(out/name) for name in files},
        stitched=dict(points=summary["merged_points"],sha256=summary["merged_sha256"]))


def seal(out,summary):
    if not (out/"planner/scan.ply").samefile(out/"scan.ply"):
        raise ValueError("Changed planner input")
    data=report(out,summary)
    with (out/"mission.json").open("x",encoding="utf8") as file:
        json.dump(data,file,allow_nan=False,indent=2)
    summary["mission_sha256"]=digest(out/"mission.json")


def verify(out,summary):
    if (summary["mission_sha256"]!=digest(out/"mission.json")
            or report(out,summary)!=read_json(out/"mission.json")):
        raise ValueError("Mission evidence changed")
