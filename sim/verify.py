"""Read back the replay and check its format, trajectory and sample-run audit."""

import json
from pathlib import Path

import numpy as np


def check(condition, description):
    if not condition:
        raise ValueError(description)


def verify(path):
    data = json.loads((path / 'scan.json').read_text(encoding='utf-8'))
    frames = data['frames']
    times = np.array([f['t'] for f in frames])
    poses = np.array([[f['x'], f['y'], f['yaw']] for f in frames])
    ends = np.array([f['end'] for f in frames])
    check(len(times) >= 60 and times[0] == 0 and times[-1] == data['duration'], 'Duration')
    check(np.allclose(np.diff(times), 1 / data['scanner']['profileHz']), 'Profile timing')
    check(np.all(np.isfinite(poses)), 'Pose data')
    step = np.diff(poses, axis=0)
    check(np.all(np.linalg.norm(step[:, :2], axis=1) < 0.22 * np.diff(times)), 'Travel speed')
    check(np.all(np.abs(step[:, 2]) < 0.04 * np.diff(times)), 'Turn rate')
    check(ends.dtype.kind == 'i' and ends[0] >= 0 and np.all(np.diff(ends) >= 0), 'Frame ranges')
    raw = (path / 'points.bin').read_bytes()
    n = data['pointCount']
    check(n > 0 and ends[-1] == n and len(raw) == n * 12, 'Point count')
    xyz = np.frombuffer(raw, dtype='<f4').reshape(n, 3)
    check(np.isfinite(xyz).all() and xyz[:, 2].min() > 0, 'Invalid XYZ values')
    header, sep, payload = (path / 'scan.ply').read_bytes().partition(b'end_header\n')
    lines = [line for line in header.decode('ascii').splitlines() if not line.startswith('comment ')]
    check(lines == ['ply', 'format binary_little_endian 1.0', f'element vertex {n}',
                    'property float x', 'property float y', 'property float z'], 'PLY header')
    check(sep and payload == raw, 'PLY data mismatch')
    audit = data['audit']
    check(audit['retainedAircraft'] + audit['retainedHangar'] == n, 'Inconsistent hit counts')
    if audit['retainedHangar']:
        print(f"Warning: {audit['retainedHangar']} background points survived filtering")
    check(min(audit['clearanceLowerBoundM'].values()) > 0, 'Insufficient clearance')
    check(np.all(np.ptp(xyz, axis=0) > [60, 50, 14]), 'Limited sample aircraft extent')

    # Independently check grouping against the estimated poses in the JSON.
    idx = np.repeat(np.arange(len(frames)), np.diff(ends, prepend=0))
    x, y, yaw = poses[idx].T
    dx, dy, dz = data['origin']
    forward = (xyz[:, 0] - x)*np.cos(yaw) + (xyz[:, 1] - y)*np.sin(yaw) - dx
    lateral = (xyz[:, 1] - y)*np.cos(yaw) - (xyz[:, 0] - x)*np.sin(yaw) - dy
    check(np.abs(forward).max() < 1e-5, 'Point assigned to the wrong profile')
    ranges = np.hypot(lateral, xyz[:, 2] - dz)
    check(ranges.min() >= 0.09999 and ranges.max() <= 30.00001, 'Return range')
    elevation = np.degrees(np.arctan2(xyz[:, 2] - dz, lateral)) % 360
    elevation[elevation > 270] -= 360
    check(np.all(np.diff(elevation)[np.diff(idx) == 0] > 0), 'Beam order')
    print(f'Checked {n:,} XYZ records, range {ranges.min():.3f} to {ranges.max():.3f} m')


if __name__ == '__main__':
    verify(Path(__file__).resolve().parents[1] / 'public/run')
