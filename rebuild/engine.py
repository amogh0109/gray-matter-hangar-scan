"""Public fixed scanner entry point. Live MuJoCo acquisition, no cached replay."""

from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import shutil
import time

import igl
import mujoco as mj
import numpy as np
from scipy.spatial import cKDTree

from . import hardware
from .engine_contacts import contacts
from .engine_registration import estimate, register
from .engine_scene import HANGAR, Rays, measure, model_from_meshes, raster, rig, scene, stl_bytes, world_mesh

PROFILES = ('preview', 'medium', '1/32', '1/20', '1/16','1/1')


def profile_label(profile):
    if profile in ('preview', 'medium'):
        return f'{profile} smoke test (subsampled, not a scanner mode)'
    return f'{profile} native angular sampling (full dome)'


def profile_settings(config, profile):
    # Preview decimation is a computation budget, not a new physical scanner mode.
    mode, stride = {'preview': ('1/32', 4), 'medium': ('1/32', 2)}.get(profile, (profile, 1))
    if profile not in PROFILES or mode not in config['profiles']:
        raise ValueError('Use preview, medium, or a supported native profile')
    cols, rows = config['profiles'][mode]
    if cols * rows > 3_000_000 and profile!='1/1':
        raise ValueError('Use 1/16 or coarser for this bounded desktop implementation')
    grid = raster(config, mode, stride)
    # Assumption: nine concurrent devices, one distance per measurement,
    # specified noise-reference rate. No verified scan-cycle overhead.
    rate = config['noise']['noise_reference_points_s']
    minimum = max(cols * rows / rate, cols / (2 * config['max_vertical_hz']))
    power = config['power']
    if minimum > min(power['typical_runtime_s'], power['capacity_wh'] * 3600 / power['scan_w']):
        raise ValueError('Acquisition exceeds single pack with no automatic charger')
    return grid, dict(mode=mode, stride=stride, profile=profile, label=profile_label(profile),
                      rate_assumption_sps=rate, verified_cycle_time=False,
                      rays_per_station=len(grid[0])*len(grid[1]), physical_grid=[cols, rows],
                      sample_time_estimate_s=minimum,
                      sample_energy_estimate_wh_per_station=minimum * power['scan_w'] / 3600)


def save_cloud(out, results, progress):
    """Stitch with estimates and a separately compiled hangar-only distance model."""
    background = Rays(model_from_meshes({'hangar': stl_bytes(HANGAR)}))
    vertices, faces = world_mesh(background.model, background.data, 0)
    tree = igl.AABB()
    tree.init(vertices, faces)
    fixtures = cKDTree([pose.origin for _, _, pose in results])

    def foreground(points):
        # Test the map-space exclusion first to avoid retracing whole walls.
        if not len(points):
            return np.zeros(0, dtype=bool)
        sep = tree.squared_distance(vertices, faces, points.astype(float))[0]
        keep = sep > .04**2
        keep[keep] = fixtures.query(points[keep])[0] > .20
        return keep

    stations, chunks = [], []
    for sid, obs, pose in results:
        progress(f'Registering S{sid:02} against measured hangar planes')
        cloud, selected = register(obs, pose, background.trace, foreground)
        chunks.append(cloud)
        filename = f'evidence/S{sid:02}.npz'
        np.savez(out / filename, origin=pose.origin, rotation=pose.rotation, ranges=obs.ranges,
                 azimuth=obs.azimuth, elevation=obs.elevation, selected=selected.astype('<i4'))
        lines = cloud[np.linspace(0, len(cloud)-1, min(48, len(cloud)), dtype=int)]
        stations.append(dict(id=sid, xyz=pose.origin.tolist(), inverted=bool(pose.rotation[2, 2] < 0),
                             rotation=pose.rotation.tolist(), points=len(cloud), lines=lines.tolist(),
                             evidence=filename, valid=int(np.isfinite(obs.ranges).sum()),
                             planeRmsM=pose.rms_m, planeInliers=pose.inliers))
    count = sum(len(c) for c in chunks)
    header = ('ply\nformat binary_little_endian 1.0\ncomment metres Z up\n'
              f'element vertex {count}\nproperty float x\nproperty float y\nproperty float z\nend_header\n')
    with (out / 'scan.ply').open('wb') as stream:
        stream.write(header.encode('ascii'))
        for chunk in chunks:
            chunk.tofile(stream)
    return stations, count


def run_scan(object_path, out_dir, progress=None, *, profile='preview', seed=42017, workers=4):
    """Create scan.ply, evidence/S01..09.npz and run.json in a fresh directory."""
    started = time.perf_counter()
    progress = progress or (lambda _: None)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    if profile=="1/1":
        from .native import run_native
        return run_native(object_path,out,progress,seed)
    config = hardware.sensor_config()
    grid, acquisition = profile_settings(config, profile)
    progress(acquisition['label'])
    if shutil.disk_usage(out).free < 256_000_000 + 9 * acquisition['rays_per_station'] * 24:
        raise OSError('Insufficient space for bounded evidence and PLY')
    (out / 'evidence').mkdir()
    progress('Compiling MuJoCo scene and checking static scanner contacts')
    layout = rig(hardware.stations(), seed)
    model = scene(object_path, layout, hardware)
    events = contacts(model)
    if events:
        (out / 'run.json').write_text(json.dumps(dict(status='Stopped at fixture collision',
            collisions=events, duration_s=0., stations=[], points=0, fiducials=[])), encoding='utf-8')
        raise ValueError('Station collision at placement. See run.json for contacting parts.')

    def acquire(setup):
        sid = setup[0]
        emitter = model.body(f'S{sid:02}').id
        observation = measure(Rays(model), setup, config, grid, seed, emitter)
        return sid, observation, estimate(observation)

    progress(f"Tracing {acquisition['rays_per_station']:,} MuJoCo rays per head")
    results = []
    with ThreadPoolExecutor(max_workers=max(1, min(6, workers))) as pool:
        for result in pool.map(acquire, layout):
            results.append(result)
            progress(f'Measured and localized S{result[0]:02}')
    stations, count = save_cloud(out, results, progress)
    report = dict(engine=f'MuJoCo {mj.__version__}', model=config['model'], profile=profile,
                  acquisition=acquisition, duration_s=None, points=count, collisions=events,
                  stations=stations, fiducials=[], registration='Measured wall and floor plane fit',
                  status=acquisition['label'] +
                         (' complete' if count else ' · no foreground returns'),
                  limitations=config['restrictions'] + [
                      'Static scanner heads only. Supports unavailable. No mobile returns.',
                      'Acquisition duration unknown. Sample budget excludes mechanical and control overhead.',
                      'Unverified dropout, beam footprint, multiple-scanner interference and battery dynamics.'],
                  processing_wall_s=round(time.perf_counter()-started, 3))
    (out / 'run.json').write_text(json.dumps(report, indent=2, allow_nan=False), encoding='utf-8')
    progress(f'Wrote {count:,} registered XYZ measurements')
    return report


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__, epilog=
        'Historical selective refinement is unsupported. Timings measure local computation only.')
    parser.add_argument('object_path', type=Path, help='Binary or ASCII STL, metres Z up')
    parser.add_argument('out_dir', type=Path, help='Fresh output directory')
    parser.add_argument('--profile', choices=PROFILES, default='preview',
                        help='preview/medium are smoke tests. Fractions trace a full dome at a listed FARO resolution.')
    parser.add_argument('--workers', type=int, choices=range(1, 7), default=4)
    parser.add_argument('--seed', type=int, default=42017)
    args = parser.parse_args()
    report = run_scan(**vars(args), progress=lambda s: print(s, flush=True))
    print(f"Computation {report['processing_wall_s']} s. Physical scan duration unverified.")


if __name__ == '__main__':
    main()
