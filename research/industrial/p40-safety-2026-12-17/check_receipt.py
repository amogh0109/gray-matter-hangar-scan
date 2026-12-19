"""Check GST Safety metadata and declared nominal inputs. No scene or point data."""
import argparse
import hashlib
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def require(condition, label):
    if not condition:
        raise ValueError(label)


def precharge(packs, chargers, table):
    """Worst scheduled time for a balanced allocation across available chargers."""
    require(type(packs) is int and packs >= 0 and type(chargers) is int and chargers > 0,
            "invalid precharge allocation")
    require(packs <= 4 * chargers, "additional manual loading required")
    return table[str(math.ceil(packs / chargers))]


def check(job, release_root=None):
    energy = read(HERE / "p40-energy.json")
    evidence = read(HERE / "p40-control.json")
    summary = read(job / "summary.json")
    files = {"instrument": "instrument", "safety": "safety-sensors", "run": "run",
             "fusion": "fusion", "motion": "mobile"}
    records = {}
    for field, filename in files.items():
        path = job / (filename + ".json")
        require(digest(path) == summary[field + "_sha256"], "summary mismatch " + field)
        records[field] = read(path)
    if release_root:
        require(digest(release_root / energy["sensor_source"]) == energy["source_sha256"],
                "release P40 profile changed")
        require(digest(release_root / evidence["receipt_links"]["safety_offer"]) ==
                summary["safety_sha256"], "Safety offer changed")
    i, s, run, m, f = (records[k] for k in ("instrument", "safety", "run", "motion", "fusion"))
    acq = run["acquisition"]
    ids = [station["id"] for station in run["stations"]]
    require(ids == energy["station_ids"] == i["station_ids"] ==
            [n for n in range(1, 18) if n != 10], "wrong station IDs")
    require(i["source_config_sha256"] == acq["sensor_sha256"] == energy["source_sha256"],
            "P40 sensor hash mismatch")
    require(i["mount"] == acq["mount"] == evidence["geometry"]["mount_as_run"]
            and acq["verified_seats"] == 48, "mount receipt")
    require(summary["mobile_profile"] == m["mobile_profile"] == f["mobile_profile"] ==
            "rbkairos-safety-d435f" and f["sensor"] == "RealSense D435f", "Safety camera mismatch")
    require([(r["model"], r["qty"]) for r in s["sensors"]] ==
            [(r["name"], r["qty"]) for r in evidence["products"]]
            and sum(r["qty"] for r in s["sensors"]) == s["sensor_total"] == 20, "product allocation")
    require(f["resolution"] == [1280, 720] and m["sensing"]["camera_rays_per_frame"] == 921600
            and set(m["sensing"]["rays_per_frame"].values()) == {541}, "mobile resolution")
    require(acq["mode"] == energy["profile"] and acq["physical_grid"] == [80555, 32446]
            and acq["stride"] == 1 and acq["rays_per_station"] == 80555 * 32446, "raster mismatch")
    p, t, g = (energy[k] for k in ("power", "timing", "charger"))
    for k in ("count", "battery", "charger", "capacity_wh", "nominal_v", "each_ah",
              "charge_upper_s_1_or_2", "typical_runtime_s", "exact_charge_s"):
        require(p[k] == i["power"][k] == acq["batteries"][k], "battery setting " + k)
    seconds = t["scan_duration_s"]
    require(seconds == acq["sample_time_estimate_s"] == i["timing"]["scan_duration_s"] == 3246,
            "timing mismatch")
    require(math.isclose(p["capacity_wh"], p["count"] * p["nominal_v"] * p["each_ah"]),
            "nominal capacity mismatch")
    for kind in ("typical", "max"):
        expected = p[kind + "_w"] * seconds / 3600
        require(math.isclose(expected, t["per_head_" + kind + "_sweep_wh"]) and
                math.isclose(expected * len(ids), t["fleet_" + kind + "_sweep_wh"]), "energy arithmetic")
    packs = p["count"] * len(ids)
    charge_s = precharge(packs, g["quantity"], g["full_charge_schedule_s_by_pack_count"])
    return dict(receipt=job.name, metadata_hashes_verified=list(files), profile=summary["mobile_profile"],
                total_inventory=s["sensor_total"], nominal_pack_count=packs,
                parallel_precharge_allowance_s=charge_s, concurrent_sweep_estimate_s=seconds,
                reported_rover_s=m["duration_s"], combined_s_excluding_overheads=round(seconds+m["duration_s"], 4),
                physical_elapsed_s=None, physical_control_verified=False, remaining_wh=None,
                new_coverage_evaluation=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("job", type=Path)
    parser.add_argument("--release-root", type=Path)
    args = parser.parse_args()
    print(json.dumps(check(args.job, args.release_root), indent=2))
