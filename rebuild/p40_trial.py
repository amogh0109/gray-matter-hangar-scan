"""Gated P40 engineering trial. Never mapped to a FARO profile or attachment."""
import hashlib
import json
from .scene_layout import ROOT
from .engine_scene import raster

MODE="0.8mm-120m-normal"
MODEL="Leica ScanStation P40"


R08_LAYOUT="trial-p40-gst-r08"
R08_IDS=(1,*range(3,10),*range(11,18))
SUPPORTED=("trial-p40-gst","trial-p40-gst-multi",R08_LAYOUT)


def is_trial(layout):
    return layout in ("trial-p40",*SUPPORTED)


def provider(layout):
    if layout in SUPPORTED:
        from research.industrial import p40_gst
        return p40_gst
    if layout=="trial-p40":
        from research.industrial import p40_mesh
        return p40_mesh
    raise ValueError("Unknown Leica installation")


def inspect(model,events,layout,head_count):
    if layout not in SUPPORTED:
        return None
    from research.industrial.p40_gst_checks import inspect_seating
    result=inspect_seating(model,events)
    expected=len(R08_IDS) if layout==R08_LAYOUT else 16
    if head_count!=expected or len(result["planned_seating"])!=3*expected:
        result["verified"]=False
    return result


def settings():
    raw=(ROOT/"p40-used.json").read_bytes()
    cfg=json.loads(raw.decode("utf-8-sig"))
    dims=cfg["profiles"][MODE]
    cols,rows=dims
    if (cfg["model"]!=MODEL or dims!=[80555,32446] or cfg["range_m"]!=[.4,120.]
            or cfg["fov_deg"]["elevation"]!=[-55,90] or cfg["columns_per_turn"]!=cols
            or rows!=round(cols*145/360)):
        raise ValueError("Unsupported P40 instrument or grid")
    p=cfg["power"]
    duration=cfg["timing"]["scan_duration_s"]
    # Leica P40/P30 User Manual, pp.117-120. Check both limits, even though
    # typical continuous runtime and instrument draw have different duty cycles.
    typical,peak=60.,95.
    if (duration<max(cols*rows/cfg["max_points_s"],cols/(2*cfg["max_vertical_hz"]))
            or duration>p["typical_runtime_s"] or duration*peak/3600>p["capacity_wh"]
            or p["count"]!=2):
        raise ValueError("Invalid rate or pack endurance")
    grid=raster(cfg,MODE,1)
    n=cfg["noise"]
    n["extra_point_error_m_per_m_beyond_25"]=(n["range_sigma_m_50m"]-n["range_sigma_m_25m"])/25
    cfg["profiles"]["1/1"]=dims
    cfg["restrictions"]+=["Engineering trial only. Logical row count, pitch phase and seam are inferred.",
        "Range accuracy treated as one-sigma correlated per-head bias plus scale. Independent scatter interpolated and extrapolated.",
        "2% assumed dropout on matte targets. Single center-ray approximation omits finite spot and mixed returns.",
        "Charge duration bound only. One scan from two full batteries, no recharge, no imagery."]
    return cfg,grid,dict(physical_grid=dims,stride=1,mode=MODE,profile="1/1",
        label="P40 engineering trial · full pitch · inferred seam",engineering_trial=True,
        sensor_config="research/industrial/p40-used.json",sensor_sha256=hashlib.sha256(raw).hexdigest(),
        rays_per_station=cols*rows,rate_assumption_sps=cols*rows/duration,verified_cycle_time=False,
        sample_time_estimate_s=duration,sample_energy_estimate_wh_per_station=duration*typical/3600,
        peak_energy_bound_wh=duration*peak/3600,batteries=p,
        phase="azimuth=k*2pi/80555. elevation=-55deg+(j+0.5)*2pi/80555. No duplicate seam.",
        range_m=cfg["range_m"],noise=n,fixture_exclusion_m=.35)

