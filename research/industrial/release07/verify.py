"""Read-only release 07 sensor receipt check. Uses only small configuration and metadata files."""
import argparse
import ast
import hashlib
import json
from pathlib import Path

MANIFEST = 'd339b6d8471b9e173d99aaf11de22739a61b9ced3239ef980d5598c0fb33ff47'
SUMMARY = 'e5eb2e9299ffb78686cd8d2ca072861e060881357b21ecf398036e5d07c00928'
ANNEX = 'research/industrial/gst-audit-2026-12-17/'
SOURCES = [
    'research/industrial/p40-used.json', 'research/industrial/trial-p40-gst.json',
    'research/industrial/p40-safety-2026-12-17/p40-energy.json',
    ANNEX+'safety-sensors-v2.json', ANNEX+'hardware-evidence.json',
    'rebuild/energy_config.json', 'rebuild/depth-envelope-v1.json',
    'rebuild/mobile_config.json', 'rebuild/p40_trial.py', 'rebuild/native_sensor.py',
    'rebuild/mobile_rig.py', 'rebuild/mobile_profiles.py', 'rebuild/mobile_physics.py',
    'rebuild/mobile_scan.py', 'rebuild/mobile_scan_sensor.py',
    'rebuild/mobile_scan_envelope.py', 'rebuild/mission_report.py'
]


def check(condition, label):
    if not condition:
        raise ValueError(label)


def read(path):
    check(path.is_file() and path.stat().st_size <= 12_000_000, path.name)
    return path.read_bytes()


def sha(path):
    return hashlib.sha256(read(path)).hexdigest()


def data(path):
    return json.loads(read(path))


def fields(record, keys):
    return {k: record[k] for k in keys.split()}


def effective(root, result):
    check(sha(root/'files.json') == MANIFEST, 'release 07 source manifest')
    manifest = data(root/'files.json')
    for filename in SOURCES:
        check(sha(root/filename) == manifest[filename], filename)
    check(sha(result/'summary.json') == SUMMARY, 'release 07 summary')
    summary, request = (data(result/(name+'.json')) for name in ('summary', 'request'))
    check(request['source_manifest_sha256'] == MANIFEST and request['summary_sha256'] == SUMMARY,
          'upload to release binding')
    check(all(summary[k] == v for k,v in request['outputs'].items()), 'upload outputs')
    receipts = dict(run='run', instrument='instrument', safety='safety-sensors',
                    motion='mobile', fusion='fusion', energy='energy', mission='mission')
    for key, name in receipts.items():
        check(sha(result/(name+'.json')) == summary[key+'_sha256'], name)
    run, ins, inv, mob, fusion, energy, mission = (data(result/(n+'.json')) for n in receipts.values())
    src = root/'rebuild'
    cfg = data(src/'mobile_config.json')
    pack = data(src/'energy_config.json')['rover']
    depth = data(src/'depth-envelope-v1.json')
    fixed, cam, laser, imu = inv['sensors']
    raw = run['acquisition']
    capture = mission['fixed']['capture']
    for rec in (summary, request, mission, fusion, run):
        check(rec['depth_noise_profile'] == 'd435f-envelope-v1' and
              rec['mobile_profile'] == 'rbkairos-safety-d435f', 'profile override')
    check(sha(src/'depth-envelope-v1.json') == summary['sensor_config_sha256'] ==
          mission['sensor_config_sha256'] == fusion['sensor_config_sha256'], 'camera SHA')
    check(mission['camera'] == fusion['sensor_config'] == depth, 'effective camera')
    check(fusion['range_m'] == depth['range_m'] == [.28, 3.] and
          cam['range_gate_m'] == cfg['sensors'][0]['range_m'] == [.30, 3.], 'active vs legacy')
    check(mission['navigation'] == cfg['sensors'][1:] and inv == data(root/(ANNEX+'safety-sensors-v2.json')),
          'navigation and factory references')
    check(raw['sensor_sha256'] == manifest['research/industrial/p40-used.json'] and
          all(raw[k] == v for k,v in capture.items()), 'fixed capture')
    check(mission['fixed']['ids'] == run['installed_ids'] == fixed['ids'] ==
          [*range(1,10), *range(11,18)] and raw['mount'] == fixed['mount_override'] == ins['mount'],
          'fixed layout')
    check(mission['stitched'] == dict(points=summary['merged_points'],sha256=summary['merged_sha256']),
          'stream identity')
    check(sum(x['qty'] for x in inv['sensors']) == 20, 'inventory')
    check(mob['sensing']['camera_rays_per_frame'] == 1280 * 720 and
          mob['sensing']['rays_per_frame'] == {'S300_front':541, 'S300_rear':541}
          and mob['sensing']['camera_views'] == 67, 'native measurement count')
    check(run['layout'] == 'trial-p40-gst' and raw['physical_grid'] == [80555,32446]
          and raw['stride'] == 1 and raw['verified_seats'] == 48, 'fixed raster and seating')
    hw = data(root/(ANNEX+'hardware-evidence.json'))
    for pointer in [x['trace'] for x in inv['sensors']] + [inv['derived_controls']['limits']]:
        filename, fragment = pointer.split('#/')
        check(filename == 'hardware-evidence.json', 'evidence companion')
        value = hw
        for key in fragment.split('/'):
            value = value[int(key)] if isinstance(value,list) else value[key]
    rig = ast.parse(read(src/'mobile_rig.py'))
    mounts = {n.targets[0].id:ast.literal_eval(n.value) for n in rig.body if isinstance(n,ast.Assign)
              and isinstance(n.targets[0],ast.Name) and n.targets[0].id in ('CAMERA','LASERS')}
    check(list(mounts['CAMERA']) == fusion['mount_floor_m'] == depth['optical']['assumed_mount_floor_m'],
          'nominal depth origin')
    nav = mission['navigation'][0]
    motion = mob['motion_limits']
    check(motion['policy'] == 'safety-ramp-v1' and not motion['verified_hardware_limits'], 'drive profile')
    check(energy['status'] == 'HOLD_UNVERIFIED' and not energy['rule3_verified'], 'energy scope')
    return dict(
        schema='gray-matter-effective-sensors-07', date='2026-12-17',
        scope='Engineering simulation. Derived read-only record. No actuation or hardware approval.',
        selection=dict(layout=run['layout'], profile=summary['profile'], mobile_profile=summary['mobile_profile'],
                       depth_noise_profile=summary['depth_noise_profile'], controller=motion['policy'],
                       energy=mob['mission_budget']['policy']),
        inventory_count=20,
        sensors=[
            dict(**fields(fixed,'model qty article ids datasheet_url grid_url'),
                 fov_deg=ins['fov_deg'], reflectance_assumed=ins['reflectance_assumed'],
                 **capture, phase=raw['phase'], rays_per_station=raw['rays_per_station'],
                 verified_cycle_time=raw['verified_cycle_time'],
                 simulation='Independent Gaussian angular errors. One Gaussian factor per head multiplies both range accuracy terms. Gaussian range scatter held below 10 m, linear to 50 m then extrapolated. Single ray per sample. Rows and phase inferred.'),
            dict(**fields(cam,'model qty article assembly'), **fields(depth,
                 'datasheet_url range_m resolution fov_deg sample_stride mode filter optical quality_spec uncertainty response'),
                 intrinsics_fx_fy_cx_cy_px=fusion['intrinsics_px'],
                 noise_model=depth['noise_model'], mount_translation_sigma_m_per_axis=.001,
                 mount_pitch_yaw_sigma_rad=.0015, raw='Z16 tails retained. Measured Z gated again for fusion.',
                 settled_views=mob['sensing']['camera_views']),
            dict(**fields(laser,'model qty article datasheet_url noise_url confirmed_in_bundle'),
                 **fields(nav,'range_m fov_deg angular_resolution_deg navigation_fov_deg response_time_s protective_range_m distance_measuring_range_m sigma_floor_m sigma_ratio dropout noise'),
                 samples_per_sweep=laser['directions'], simulated_sweeps_hz=mob['sensing']['hz'],
                 mounts_floor_xyz_m_yaw_deg=mounts['LASERS'],
                 processing='Gaussian range error. Gate before and after noise, apply stochastic loss, then restrict to +/-120 degrees.'),
            dict(**fields(imu,'model qty datasheet_url confirmed_in_bundle measurements_enabled role'),
                 fov_deg=None, range_m=None, resolution=None, noise=None, reason='Inactive inertial unit. No optical or inertial observations.')
        ],
        inactive_depth_defaults=fields(cfg['sensors'][0],'model range_m sigma_floor_m sigma_ratio dropout'),
        robot=dict(**fields(inv['offer'],'model dealer_sku variant datasheet_url sku_confirmed_for_installed_sensors'),
                   **fields(cfg,'mass_kg payload_kg dimensions_m vendor_mesh_envelope_m speed_max_m_s hardware_acceleration_m_s2'),
                   nominal=cfg['test_only'], effective_ramp=motion,
                   geometry=fields(mob['mobile_hardware'],'wheel_radius_m wheel_geometry wheel_acceleration_reference_rad_s2 controller_source limits_note mechanical_gap'),
                   encoder_model='Independent scale per wheel fixed for the mission. Initial S300 wall fit and wheel odometry.',
                   controller_comparison_only=fields(hw['controller'],'radius_track_base_m xy_velocity_m_s xy_signed_acceleration_m_s2 yaw_rate_rad_s yaw_acceleration_rad_s2 wheel_rate_rad_s wheel_acceleration_rad_s2')),
        power=dict(status=energy['status'], per_head=fields(raw['batteries'],'battery count capacity_wh charger typical_runtime_s charge_upper_s_1_or_2 exact_charge_s'),
                   rover_pack=pack['pack'], rover_runtime_upper_s=pack['runtime_upper_s'],
                   rover_charge_s=pack['charge_schedule_s'],
                   **fields(mob['mission_budget'],'simultaneous_scan_s drive_s known_powered_delay_s accounted_powered_s automatic_charge_credit_wh')),
        sha256=dict(files_manifest=MANIFEST, source={k:manifest[k] for k in SOURCES},
                    records={n+'.json':summary[k+'_sha256'] for k,n in receipts.items()} | {'summary.json':SUMMARY},
                    reported_payloads={k+'.ply':summary[v+'_sha256'] for k,v in [('scan','fixed'),('mobile','mobile'),('merged','merged')]}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('release_root',type=Path)
    parser.add_argument('result_dir',type=Path)
    args = parser.parse_args()
    actual = json.loads(json.dumps(effective(args.release_root, args.result_dir)))
    check(actual == data(Path(__file__).with_name('sensors.json')), 'effective config differs')
    print('PASS | release 07 sensor settings, evidence pointers, source and receipt hashes. No PLY read.')
