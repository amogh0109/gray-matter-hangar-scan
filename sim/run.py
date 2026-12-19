"""Generate the local development replay. Run with Python 3.11."""

import argparse
from collections import Counter
import json
from pathlib import Path
from time import perf_counter

import numpy as np

import pipeline as client
from simulator import Scene, clearance, drive, load_stl
from verify import verify


PUBLIC = Path(__file__).resolve().parents[1] / 'public'
SEED = 787


def collect(scene, background, actual, estimated, mount, rng):
    # Work in fixed-size blocks to bound the memory used for ray intersections.
    counts, chunks, errors = [], [], []
    audit = Counter()
    for start in range(0, len(actual), 256):
        batch = slice(start, start + 256)
        ranges, trace = scene.scan(actual[batch], mount, rng)
        points, indices = client.register(estimated[batch], mount, ranges, background.distance)
        chunks.append(points)
        profile = indices // len(client.ANGLES)
        counts.extend(np.bincount(profile, minlength=len(actual[batch])))
        stats, error = trace.evaluate(ranges, indices, points)
        audit.update(stats)
        errors.append(error)
    displacement = np.concatenate(errors)
    if not len(displacement):
        raise ValueError('No returns survived registration')
    audit['hitDisplacementRmsM'] = float(np.sqrt(np.mean(displacement**2)))
    audit['hitDisplacementP95M'] = float(np.percentile(displacement, 95))
    return np.concatenate(chunks).astype('<f4'), np.cumsum(counts), dict(audit)


def export(path, metadata, points):
    path.mkdir(exist_ok=True)
    payload = points.tobytes(order='C')
    header = ('ply\nformat binary_little_endian 1.0\n'
              'comment metres Z up\n'
              f'element vertex {len(points)}\n'
              'property float x\nproperty float y\nproperty float z\nend_header\n')
    (path / 'points.bin').write_bytes(payload)
    (path / 'scan.ply').write_bytes(header.encode('ascii') + payload)
    (path / 'scan.json').write_text(json.dumps(metadata, separators=(',', ':'), allow_nan=False),
                                    encoding='utf-8')
    verify(path)


def main(profile_hz=client.PROFILE_HZ, seed=SEED, output=PUBLIC / 'run'):
    start = perf_counter()
    robot = json.loads((PUBLIC / 'robot/sensor.json').read_text(encoding='utf-8-sig'))
    mount = list(robot['origin'])
    mount[2] = round(mount[2] + client.MOUNT_RISE, 6)
    if not (0.25 <= mount[2] <= 0.33 and np.linalg.norm(mount[:2]) <= 0.1):
        raise ValueError('Review the assumed clearance envelope for this mount')

    t, ds, turns = client.plan(profile_hz)
    rng = np.random.default_rng(seed)
    actual, encoder, gyro = drive(ds, turns, rng)
    estimated = client.estimate(encoder, gyro)
    hangar = load_stl(PUBLIC / 'models/Hangar_model.stl')
    aircraft = load_stl(PUBLIC / 'models/b787_10.stl')
    separation = {'hangar': clearance(actual, hangar), 'aircraft': clearance(actual, aircraft)}
    if min(separation.values()) <= 0:
        raise ValueError('Swept clearance could not be established')

    points, ends, audit = collect(Scene(hangar, aircraft), Scene(hangar),
                                  actual, estimated, mount, rng)
    pose_error = np.linalg.norm(actual[:, :2] - estimated[:, :2], axis=1)
    audit.update(clearanceLowerBoundM=separation,
                 odometryXYRmsM=float(np.sqrt(np.mean(pose_error**2))),
                 odometryXYMaxM=float(pose_error.max()),
                 boundsM=[points.min(axis=0).tolist(), points.max(axis=0).tolist()])
    frames = [dict(t=float(time), x=round(x.item(), 7), y=round(y.item(), 7),
                   yaw=round(yaw.item(), 9), end=int(end))
              for time, (x, y, yaw), end in zip(t, estimated, ends, strict=True)]
    metadata = {
        'robot': robot['robot'], 'sensor': 'Hokuyo UTM-30LX-EW (vertical)',
        'origin': mount, 'duration': float(t[-1]), 'frames': frames,
        'aircraftScale': 1, 'hangarScale': 1, 'aircraftOffset': [0, 0, 0],
        'hangarOffset': [0, 0, 0], 'pointCount': len(points), 'seed': seed,
        'description': 'Fixed development loop and aisle pass. Frames use estimated wheel and gyro odometry.',
        'plannedDistanceM': float(ds.sum()),
        'scanner': {
            'datasheet': 'https://www.hokuyo-aut.jp/search/single.php?serial=170',
            'mountReference': robot['model'], 'riseM': client.MOUNT_RISE,
            'plane': 'YZ, from +Y through +Z toward -Y',
            'nativeFovDeg': 270, 'sectorDeg': [-2, 182], 'angularStepDeg': client.STEP_DEG,
            'nativeHz': 40, 'profileHz': profile_hz, 'rangeM': client.RANGE,
            'rangeSigmaM': [0.010, 0.030], 'breakpointM': 10, 'biasM': 0.005,
            'angleSigmaDeg': 0.02, 'quantizationM': 0.001,
        },
        'audit': audit,
    }
    export(output, metadata, points)
    print(json.dumps(audit, indent=2))
    print(f'{len(frames)} frames in {t[-1]:g} simulated seconds, generated in {perf_counter()-start:.2f}s')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--hz', type=float, choices=(1, 2, client.PROFILE_HZ, 4), default=client.PROFILE_HZ)
    parser.add_argument('--seed', type=int, default=SEED)
    parser.add_argument('--output', type=Path, default=PUBLIC / 'run')
    args = parser.parse_args()
    main(args.hz, args.seed, args.output)
