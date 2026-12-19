"""Offline elapsed-time and dynamics checks. No runner import, motion control or scoring."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from .energy import IDS, ROOT, audit


def elapsed_budget(report, repetitions=1):
    """Debit each supplier rating independently. No charge credit or SOC estimate.

    Two scenarios bound the *included time windows* only. The first powers
    each device for its own stage. The second powers all devices throughout.
    Unknown startup, handoff, recharge and shutdown durations are not zeroed.
    """
    if report.get("mode") != "post_run" or not report.get("trace"):
        raise ValueError("Completed Safety timing required")
    if type(repetitions) is not int or not 1 <= repetitions <= 1000:
        raise ValueError("Invalid repetition count")
    heads = [f"S{i:02d}" for i in IDS]
    packs = report["devices"]
    scan = packs[heads[0]]["scan_s"]
    drive = report["trace"]["duration_s"]
    if not (np.isfinite([scan, drive]).all() and min(scan, drive) > 0
            and all(packs[k]["scan_s"] == scan for k in heads)):
        raise ValueError("Inconsistent or missing schedule")
    scenarios = {}
    for both in (False, True):
        rows = {}
        for key in heads + ["rover"]:
            p = packs[key]
            rover = key == "rover"
            rating = "runtime_upper_s" if rover else "typical_runtime_s"
            budget = p[rating]
            fixed_s = scan if both or not rover else 0
            motion_s = drive if both or rover else 0
            debit = fixed_s + motion_s
            if not np.isfinite(budget) or budget <= 0:
                raise ValueError("Invalid rating")
            # A rating, not guaranteed usable endurance. No mid-run charging.
            after = budget - repetitions * debit
            first_excess = int(budget // debit) + 1
            rows[key] = dict(rating=rating, start_rated_s=budget, fixed_debit_s=fixed_s,
                             after_fixed_first_s=round(budget-fixed_s, 6), drive_debit_s=motion_s,
                             after_first_s=round(budget-debit, 6), after_requested_s=round(max(0,after),6),
                             deficit_s=round(max(0,-after),6), first_exceedance=first_excess,
                             exceeds=after < 0, actual_remaining_s=None, soc=None, charge_credit_s=0,
                             recharge_allowance_s=p.get("charge_schedule_s"))
        scenarios["both_stages" if both else "own_stage"] = dict(
            devices=rows, exceeds=any(row["exceeds"] for row in rows.values()),
            first_exceedance=min(row["first_exceedance"] for row in rows.values()))
    first = packs[heads[0]]
    # The power examples and the rated-time series describe different
    # conditions. Never use one to silently extend the other.
    nominal = first["nominal_wh"]
    def example(wh):
        if not np.isfinite([nominal,wh]).all() or min(nominal,wh) <= 0:
            raise ValueError("Invalid scanner allowance")
        balance = nominal-repetitions*wh
        return dict(per_sweep_wh=wh, after_first_wh=nominal-wh,
                    after_requested_wh=max(0,balance), deficit_wh=max(0,-balance),
                    first_nominal_exceedance=int(nominal//wh)+1)
    return dict(repetitions=repetitions, scenarios=scenarios, eligible_for_dispatch=False,
                rated_start_assumption="Full rated window per pack. No measured SOC or extra battery.",
                excluded="Unknown startup, transfer, return and shutdown. No charging or swap.",
                simultaneous_heads=len(heads), simulated_drive_s=drive, estimated_fixed_s=scan,
                per_head_scan_only=dict(pair_nominal_wh=nominal, typical=example(first["typical_scan_wh"]),
                    maximum=example(first["maximum_power_scan_wh"])),
                rover_duty_wh=report["devices"]["rover"]["measured_wh"])


def motion_check(out, report):
    """Post-run physics differences only. Never feeds simulator or measurement clients."""
    cfg = json.loads((ROOT/"rebuild/mobile_config.json").read_bytes())
    hw = json.loads((ROOT/"research/industrial/gst-audit-2026-12-17/hardware-evidence.json").read_bytes())
    control = hw["controller"]
    mobile = json.loads((out/"mobile.json").read_bytes())
    peak = mobile["sweep"]["attempted_motion"]
    dt = cfg["test_only"]["dt_s"]
    path = out/"mobile-physics-motion.bin"
    with path.open("rb") as source:
        if hashlib.file_digest(source,"sha256").hexdigest() != report["trace"]["trace_sha256"]:
            raise ValueError("Motion receipt changed")
    # Per-step finite differences in MuJoCo's two slide, yaw and four wheel DOFs.
    # Absolute positions and scene geometry never leave this isolated physics check.
    data = np.memmap(path,mode="r",dtype=[("t","<f8"),("q","<f8",7),("skip","V9")])
    if (len(data) != report["trace"]["physics_intervals"] + 1 or
            not np.allclose(np.diff(data["t"]),dt,atol=1e-9,rtol=0)):
        raise ValueError("Missing time steps")
    v = np.diff(data["q"],axis=0) / dt
    a = np.diff(v,axis=0,prepend=np.zeros((1,7))) / dt
    # Differencing archived doubles twice magnifies angular rounding error.
    for actual, key in ((abs(v).max(0),"peak_abs_rate"),(a.min(0),"min_acceleration"),
                        (a.max(0),"max_acceleration")):
        if not np.allclose(actual,peak[key],atol=1e-6,rtol=0):
            raise ValueError("Endpoint differences disagree with recorded joint rates")
    speed = np.linalg.norm(v[:,:2],axis=1)
    accel = np.linalg.norm(a[:,:2],axis=1)
    radius,track,wheelbase = hw["robot"]["xacro_radius_track_base_m"]
    fr,fl,bl,br = v[:,3:].T * (radius/4)
    wheel_speed = np.hypot(fr+fl+bl+br, fr-fl+bl-br)
    wheel_yaw = (fr-fl-bl+br)/((track+wheelbase)/2)
    test = cfg["test_only"]
    xy_force = np.array(peak["actuator_force_limits"])[:2,1]
    if not np.array_equal(xy_force,[xy_force[0]]*2):
        raise ValueError("Asymmetric drive requires a different load check")
    max_mass = cfg["mass_kg"] + cfg["payload_kg"]
    def outside(x, key):
        lo,hi = control[key]
        return int(np.count_nonzero((x < lo-1e-6) | (x > hi+1e-6)))
    return dict(intervals=len(v), trace_sha256=report["trace"]["trace_sha256"],
                peak_planar_m_s=float(speed.max()), peak_planar_m_s2=float(accel.max()),
                peak_yaw_rad_s=float(abs(v[:,2]).max()), peak_yaw_rad_s2=float(abs(a[:,2]).max()),
                peak_wheel_rad_s=float(abs(v[:,3:]).max()), peak_wheel_rad_s2=float(abs(a[:,3:]).max()),
                peak_wheel_to_slide_speed_difference_m_s=float(abs(wheel_speed-speed).max()),
                peak_wheel_to_hinge_yaw_rate_difference_rad_s=float(abs(wheel_yaw-v[:,2]).max()),
                above_test_planar_slew_steps=int(np.sum(accel > test["acceleration_m_s2"]+1e-6)),
                above_test_yaw_slew_steps=int(np.sum(abs(a[:,2]) > test["yaw_acceleration_rad_s2"]+1e-6)),
                above_catalog_speed_steps=int(np.sum(speed > cfg["speed_max_m_s"]+1e-6)),
                vendor_simulation_only=dict(yaw_rate_excursions=outside(v[:,2],"yaw_rate_rad_s"),
                    yaw_accel_excursions=outside(a[:,2],"yaw_acceleration_rad_s2"),
                    wheel_rate_excursions=outside(v[:,3:],"wheel_rate_rad_s"),
                    wheel_accel_excursions=outside(a[:,3:],"wheel_acceleration_rad_s2")),
                unloaded_mass_kg=cfg["mass_kg"], max_payload_kg=cfg["payload_kg"],
                model_axis_force_limit_n=float(xy_force[0]),
                max_loaded_ideal_axis_accel_m_s2=float(xy_force[0]/max_mass),
                axis_force_needed_at_requested_slew_full_payload_n=max_mass*test["acceleration_m_s2"],
                hardware_certified=False, includes_payload_simulation=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("--repetitions",type=int,default=1)
    parser.add_argument("--output",type=Path)
    args = parser.parse_args()
    report = audit(args.run)
    result = dict(source=args.run.name, status=report["status"], checks=report["checks"],
                  timed=elapsed_budget(report,args.repetitions), dynamics=motion_check(args.run,report))
    payload = json.dumps(result,indent=2,allow_nan=False)+"\n"
    if args.output:
        if args.run.resolve() in args.output.resolve().parents:
            parser.error("Write outside the immutable receipt")
        with args.output.open("x",encoding="utf8") as stream:
            stream.write(payload)
    else:
        print(payload,end="")


if __name__ == "__main__":
    main()
