"""Offline GST engineering checks. No simulator, scene, cloud, scoring or network."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
P40 = HERE.parent / "p40-used.json"
MOBILE = ROOT / "rebuild/mobile_config.json"
EVIDENCE = HERE / "hardware-evidence.json"


def read(p):
    return json.loads(p.read_bytes())


def digest(p):
    return sha256(p.read_bytes()).hexdigest()


def expect(condition, msg):
    if not condition:
        raise ValueError(msg)


def envelope(wheels, times, spec):
    """Wheel joint sensor samples only. Apply the recorded model's kinematics."""
    c = spec["controller"]
    r, track, base = spec["robot"]["xacro_radius_track_base_m"]
    dt = np.diff(times)
    expect(len(times) >= 3 and np.all(np.isfinite(times)) and np.all(dt > 0), "bad sample time")
    expect(wheels.shape == (len(times), 4) and np.isfinite(wheels).all(), "bad wheel telemetry")
    speed = np.diff(wheels, axis=0) / dt[:, None]
    accel = np.diff(speed, axis=0) / ((dt[1:] + dt[:-1])[:, None] / 2)
    inverse = r / 4 * np.array([[1, 1, 1, 1], [1, -1, 1, -1], [1, -1, -1, 1]])
    inverse[2] /= (track + base) / 2
    v, a = speed @ inverse.T, accel @ inverse.T
    parts = {"wheel_rate_rad_s": speed, "wheel_acceleration_rad_s2": accel,
             "xy_velocity_m_s": v[:, :2], "xy_signed_acceleration_m_s2": a[:, :2],
             "yaw_rate_rad_s": v[:, 2:], "yaw_acceleration_rad_s2": a[:, 2:]}
    report = {}
    for name, data in parts.items():
        lo, hi = c[name]
        report[name] = {"min": round(float(data.min()), 7), "max": round(float(data.max()), 7),
                        "outside_intervals": int(np.any((data < lo) | (data > hi), axis=1).sum())}
    return {"samples": len(times), "max_interval_s": round(float(dt.max()), 6), "observations": report}


def verify_offer(offer, ledger):
    products = offer["sensors"]
    expect([s["qty"] for s in products] == [16, 1, 2, 1] and sum(s["qty"] for s in products) ==
           offer["sensor_total"] == 20, "perception slots")
    expect(products[1]["article"] == "82635D435FDK" and products[1]["model"] == "RealSense D435f",
           "incorrect Safety camera")
    expect(products[2]["article"] == "1050193" and not products[2]["confirmed_in_bundle"]
           and not products[3]["confirmed_in_bundle"], "unverified supplier options")
    expect(all(s["datasheet_url"].startswith("https://") for s in products), "datasheet links")
    rows = {r["id"]: r for r in ledger["lines"]}
    expect(len(rows) == len(ledger["lines"]) == 13, "line inventory")
    expect([rows[k]["quantity"] for k in ["F1", "M3", "M4", "M5"]] == [16, 1, 2, 1], "BOM sensor count")
    expect(rows["F5"]["quantity"] == 32 and all(rows[k]["quantity"] == 16 for k in
           ["F2", "F3", "F4", "F6", "F7"]), "fixed kit inventory")
    expect({k for k, v in rows.items() if v["unit_usd"] != 0} == {"F1", "F2", "F3", "M1"}, "double counting")
    expect(rows["M1"]["unit_usd"] == 44950 * ledger["eur_to_usd"] == offer["offer"]["price_usd"]
           and rows["F1"]["unit_usd"] == 27360 * ledger["eur_to_usd"], "currency conversion")
    expect(all(v["extended_usd"] == v["unit_usd"] * v["quantity"] for v in rows.values()),
           "line extensions")
    expect(sum(v["extended_usd"] for v in rows.values()) == ledger["scenario_total_usd"] == 580784.25,
           "equipment estimate")


def verify_config(spec, mobile_path=MOBILE):
    p, rover = read(P40), read(mobile_path)
    verify_offer(read(HERE / "safety-sensors-v2.json"), read(HERE / "cost-ledger-v2.json"))
    fixed, mobile, limits = spec["p40"], spec["mobile_sensors"], spec["controller"]
    for item in [fixed, spec["robot"], limits, *mobile]:
        for ref in item["source"] + item.get("charger_source", []):
            source = spec["sources"][ref.split()[0]]
            expect(source["url"].startswith("https://"), "missing source")
    for name, ref in spec["sources"].items():
        if ref["url"].endswith(".xacro"):
            path = ROOT / "rebuild/mobile_assets" / ref["url"].split("/")[-1]
            expect(digest(path) == ref["sha256"], "changed vendor file " + name)
    expect([s["quantity"] for s in rover["sensors"]] == [s["qty"] for s in mobile] == [1, 2, 1],
           "mobile quantities changed")
    expect(fixed["qty"] + sum(s["qty"] for s in mobile) == spec["conservative_sensor_count"] == 20,
           "sensor allocation")
    expect(str(fixed["order"]) == p["manufacturer_article"] and fixed["qty"] == len(p["station_ids"]),
           "P40 identity or count")
    expect(p["profiles"][fixed["selected_mode"]] == [fixed["points_per_turn"], fixed["trial_rows_inferred"]],
           "P40 raster")
    expect(p["range_m"] == [fixed["min_range_m"], fixed["mode_max_range_m"]]
           and p["fov_deg"]["vertical"] == fixed["vertical_deg"], "P40 limits")
    expect(p["power"]["count"] == fixed["nominal_pack_count"]
           and p["power"]["charge_upper_s_1_or_2"] == fixed["charge_pair_allowance_s"], "P40 power")
    expect(rover["payload_kg"] == spec["robot"]["max_payload_kg"]
           and rover["speed_max_m_s"] == spec["robot"]["speed_upper_m_s"], "base variant")
    expect(rover["hardware_acceleration_m_s2"] is None and rover["power"]["charge_s"] is None,
           "New hardware evidence requires a review")
    camera, laser, imu = rover["sensors"]
    expect(camera["resolution"] == mobile[0]["resolution"] and camera["fov_deg"] == mobile[0]["fov_deg"]
           and camera["sample_stride"] == camera["stopped_sample_stride"] == 1, "camera profile")
    expect(laser["simulated_fov_deg"] == mobile[1]["horizontal_deg"]
           and laser["angular_resolution_deg"] == mobile[1]["angular_pitch_deg"], "S300 sampling")
    return {"mobile_current_sha256": digest(mobile_path), "p40_current_sha256": digest(P40),
            "configured_camera": camera["model"], "safety_camera_name_matches": "D435f" in camera["model"],
            "supplement_sha256": digest(EVIDENCE), "count": spec["conservative_sensor_count"],
            "controller_geometry_matches": limits["radius_track_base_m"] == spec["robot"]["xacro_radius_track_base_m"]}


def verify_run(folder, spec, fixed_only):
    run = read(folder / "run.json")
    acq = run["acquisition"]
    p = spec["p40"]
    expect(run["layout"] in ("trial-p40-gst", "trial-p40-gst-multi"), "GST layout required")
    expect(sorted(s["id"] for s in run["stations"]) == read(P40)["station_ids"], "station IDs")
    expect(acq["sensor_sha256"] == digest(P40), "recorded P40 configuration drift")
    expect(acq["mode"] == p["selected_mode"] and acq["stride"] == 1 and
           acq["physical_grid"] == [p["points_per_turn"], p["trial_rows_inferred"]], "recorded raster")
    expect(acq["mount"] == {"tripod": "Leica GST120-9 667301", "tribrach": "GDF323 777970",
                            "star": "GST4 332200"} and acq["verified_seats"] == 48, "mount override")
    duration = acq["sample_time_estimate_s"]
    energy = duration * max(p["power_W_typical_max"]) / 3600
    capacity = float(np.prod(p["single_pack_V_Ah"])) * p["nominal_pack_count"]
    expect(duration == p["full_dome_estimate_s"] and energy <= capacity, "nominal energy screen")
    out = {"run": folder.name, "layout": run["layout"], "fixed_only_checked": fixed_only,
           "verified_seats_reported": acq["verified_seats"], "nominal_pair_Wh": round(capacity, 3),
           "peak_sweep_Wh": round(energy, 4), "physical_full_duration_s": None}
    if fixed_only:
        return out
    m = read(folder / "mobile.json")
    sensor = m["sensing"]
    expect(sensor["camera_rays_per_frame"] == 1280 * 720 and sensor["rays_per_frame"] ==
           {"S300_front": 541, "S300_rear": 541}, "recorded mobile raster")
    samples = m["trajectory"]
    result = envelope(np.array([s["wheels"] for s in samples]), np.array([s["time"] for s in samples]), spec)
    expect(all(v["outside_intervals"] == 0 for v in result["observations"].values()),
           "sampled motion exceeds reference controller envelope")
    out.update(wheel_check=result, mobile_elapsed_s=m["duration_s"],
               mobile_plus_fixed_s_excluding_overheads=round(duration + m["duration_s"], 3),
               mobile_recorded_config_reference=m["config"], active_depth_views=sensor["camera_views"])
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--run", type=Path)
    ap.add_argument("--mobile-config", type=Path, default=MOBILE)
    ap.add_argument("--require-safety-camera", action="store_true", help="Reject a D435 predecessor name")
    ap.add_argument("--fixed-only", action="store_true", help="Only check the fixed metadata")
    ap.add_argument("--require-hardware", action="store_true", help="Fail closed for unresolved evidence")
    args = ap.parse_args()
    spec = read(EVIDENCE)
    result = verify_config(spec, args.mobile_config)
    if args.require_safety_camera:
        expect(result["safety_camera_name_matches"], "D435f absent in active configuration")
    if args.run:
        result.update(verify_run(args.run, spec, args.fixed_only))
    result["industrial_release"] = False
    result["open"] = spec["unresolved"]
    print(json.dumps(result, indent=2))
    return 2 if args.require_hardware else 0


if __name__ == "__main__":
    raise SystemExit(main())
