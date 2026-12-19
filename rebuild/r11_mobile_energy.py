"""R11 mobile engineering time and known-component energy sensitivities."""
import json
from pathlib import Path
from .r08_capture import digest

ROOT=Path(__file__).resolve().parents[1]


def audit(fixed_s,motion_s,exposures):
    inventory=ROOT/'rebuild/r08_inventory.json'
    source=ROOT/'research/industrial/release11/wrist-power-evidence.json'
    base=json.loads(inventory.read_bytes())['power']
    camera=json.loads(source.read_bytes())['mr130']
    elapsed=fixed_s+motion_s
    return dict(scope='Engineering power sensitivities from actual modeled elapsed time; loaded base draw and charge unknown',
        inventory_sha256=digest(inventory),camera_power_evidence_sha256=digest(source),
        fixed_wait_s=fixed_s,drive_arm_scan_s=motion_s,modeled_powered_elapsed_s=elapsed,native_exposures=exposures,
        catalogue_rover_max_runtime_s=base['catalogue_max_runtime_s'],
        within_catalogue_time_ceiling=elapsed<=base['catalogue_max_runtime_s'],
        battery_nominal_wh=base['pack_v']*base['pack_ah'],usable_wh=base['robot_usable_wh'],
        loaded_runtime_s=base['loaded_runtime_s'],charge_s=base['charge_s'],charge_credit_wh=0,
        arm_typical_program_wh=base['arm_typical_program_w']*motion_s/3600,
        camera_idle_during_fixed_wh=camera['vendor_idle_w']*fixed_s/3600,
        camera_continuous_tdp_during_motion_wh=camera['vendor_continuous_stream_tdp_w']*motion_s/3600,
        camera_vendor_peak_w=camera['vendor_peak_w_figures'],camera_peak_duration_s=camera['actual_peak_duration_s'],
        base_output_v=camera['nominal_rover_base_output_v'],base_output_current_a=camera['rated_rover_base_output_a'],
        required_camera_supply_v=camera['required_source_v'],required_camera_supply_a=camera['required_source_a'],
        arm_idle_and_base_drive_energy_wh=None,auxiliary_supply_qualified=False,
        physical_dispatch=False,status='HOLD_UNVERIFIED')
