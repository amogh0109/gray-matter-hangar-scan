"""Read-only configuration and resource arithmetic. No sensing, object or score input."""
import json
import math
from pathlib import Path


HERE = Path(__file__).resolve().parent


def load(name):
    return json.loads((HERE/name).read_text(encoding="utf-8-sig"))


def check():
    cfg = load("full-native.json")
    bom = load("full-native-bom.json")
    base = load("../../rebuild/sensors.json")
    fixed, mobile = cfg["fixed"], cfg["mobile"]
    depth, laser, imu = mobile["sensors"]
    assert not cfg["hardware_release"]
    assert fixed["station_ids"] == list(range(1, 10))
    assert fixed["inverted_station_ids"] == [9]
    assert fixed["stride"] == depth["sample_stride"] == depth["stopped_sample_stride"] == 1
    assert fixed["profile"] == "1/1"
    assert all(fixed["noise"][k] == base["noise"][k] for k in fixed["noise"])
    cols, rows = fixed["profiles"]["1/1"]
    assert [cols, rows] == base["profiles"]["1/1"]
    assert rows == round(cols * 150 / 360) and fixed["pitch_deg"] == 360 / cols
    assert depth["example_depth_fps"] in depth["usb3_depth_fps_options"]
    assert depth["range_m"][0] >= depth["minimum_z_m_at_native"]
    assert laser["samples_inclusive"] == 1 + laser["fov_deg"][0] / laser["angular_resolution_deg"]
    conservative = fixed["quantity"] + sum(s["quantity"] for s in (depth,laser,imu))
    assert conservative == 13 and conservative <= cfg["count"]["maximum_perception_products"]
    assert all(s["qty"] == 0 for s in bom["excluded_alternatives"])
    assert bom["verified_installed_cost_usd"] is None
    assert all(line["source"].startswith("https://") for line in bom["lines"]+bom["excluded_alternatives"])
    priced = sum(row["qty"]*row["unit_usd_estimate"] for row in bom["lines"] if row["unit_usd_estimate"] is not None)
    rays = cols * rows
    power = fixed["power"]
    floor_s = max(cols / (2 * fixed["max_vertical_hz"]), rays / fixed["noise"]["noise_reference_points_s"])
    only = floor_s * power["scan_w"] / 3600
    step = math.radians(fixed["pitch_deg"])
    return {
        "physical_release":False,
        "priced_references_only_usd":round(priced, 2),
        "unknown_amount_lines":sum(line["unit_usd_estimate"] is None for line in bom["lines"]),
        "count_if_navigation_bundled":fixed["quantity"]+1,
        "count_if_catalog_sensors_separate":conservative,
        "fixed_rays_one_pass":rays*fixed["quantity"],
        "float32_full_rasters_bytes":4*rays*fixed["quantity"],
        "D435_pixels":math.prod(depth["resolution"]),
        "D435_bytes_1min_Z16_6fps":math.prod(depth["resolution"])*2*60*depth["example_depth_fps"],
        "screen_only_no_overhead_at_122k":[
            {"passes":i, "seconds":round(i*floor_s,2), "wh_per_head":round(i*only,2),
             "exceeds_nominal_pack":i*only>power["capacity_wh"]} for i in (1,2,3)],
        "normal_square_grid_no_gap_distance_m_for_constant_normal_error_mm":{
            str(e):round(math.sqrt(2*(3**2-e**2))/1000/step,3) for e in (0,1,2)},
        "sensitivity_only": {
            "half_pitch_arcsec":3600*fixed["pitch_deg"]/2,
            "rotation_offset_mm_at_5m_0.05_deg": round(math.tan(math.radians(.05))*5000,3),
            "time_skew_mm_10ms_at_0.35m_s":.35*10,
            "turn_skew_mm_10ms_at_0.32rad_s_5m":.32*5*10,
            "right_stereo_check_rays_per_full_frame_up_to":math.prod(depth["resolution"])
        }
    }


if __name__ == "__main__":
    print(json.dumps(check(), indent=2, allow_nan=False))
