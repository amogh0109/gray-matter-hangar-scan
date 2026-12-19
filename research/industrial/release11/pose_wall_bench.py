"""Replay measured S300 samples against known hangar planes, independently of scoring."""
import json
from pathlib import Path

import numpy as np

ROOT = Path('F:/GrayMatter-runs')


def frame_fit(xyz, pose):
    c, s = np.cos(pose[2]), np.sin(pose[2])
    local = xyz[:, :2] @ np.array([[c, s], [-s, c]])
    world = local + pose[:2]
    rows, residuals, tests, walls = [], [], [], []
    for axis, half in enumerate((40., 36.)):
        for wall in (-half, half):
            ids = np.flatnonzero(np.abs(world[:, axis]-wall) < .16)
            if len(ids) < 60 or np.ptp(local[ids, 1-axis]) < 3.:
                continue
            jac = np.zeros((len(ids), 3))
            jac[:, axis] = 1.
            jac[:, 2] = local[ids, 1-axis] * (-1 if axis == 0 else 1)
            rows.append(jac)
            residuals.append(wall-world[ids, axis])
            tests.append(np.arange(len(ids)) % 4 == 0)
            walls.append(('xy'[axis], wall))
    if not rows:
        return None
    a, b, test = np.concatenate(rows), np.concatenate(residuals), np.concatenate(tests)
    fit = np.zeros(3)
    for _ in range(5):
        weights = (~test) / (1 + ((b-a@fit)/.045)**2)
        wa = np.sqrt(weights)[:, None] * a
        fit = np.linalg.lstsq(wa, np.sqrt(weights)*b, rcond=1e-7)[0]
    rank = np.linalg.matrix_rank(wa)
    cov = .03**2 * np.linalg.pinv(wa.T@wa)
    supported = sorted({0 if axis == 'x' else 1 for axis, _ in walls} | {2})
    # Null directions are explicitly absent, never zero-variance coordinates.
    return dict(walls=walls, inliers=len(a), rank=int(rank), correction=fit.tolist(),
                tested_before_mm=float(1000*np.mean(np.abs(b[test]))),
                tested_after_mm=float(1000*np.mean(np.abs((b-a@fit)[test]))),
                conditional_std_mm_mrad={str(i):float(1000*np.sqrt(cov[i,i])) for i in supported})


def inspect(folder):
    m = json.loads((folder/'motion.json').read_bytes())
    with np.load(folder/'s300.npz') as z:
        points, lengths = z['points'], z['lengths']
    assert lengths.sum() == len(points) and np.isfinite(points).all()
    assert len(m['strips']) == 1 and len(lengths) == len(m['s300_counts'])
    # The controller's launch sweep precedes the initial 1s wait. Subsequent
    # sweeps occur immediately before each drive tick. Infer this ordering only
    # for the verified single global approach in these two records.
    est = m['estimates'][:len(lengths)-1]
    times = np.array([r['t'] for r in est])
    assert abs(times[0]-1.) < 1e-6 and np.allclose(np.diff(times), .1, atol=1e-6)
    assert times[-1] < m['arm_plans'][0]['t']
    poses = [m['launch_fit']['initial']] + [r['pose'] for r in est]
    offsets = np.r_[0, np.cumsum(lengths)]
    hits = []
    for i, pose in enumerate(poses):
        result = frame_fit(points[offsets[i]:offsets[i+1]], np.array(pose))
        if result is not None:
            result['inferred_time_s'] = 0. if i == 0 else float(times[i-1])
            hits.append(result)
    return dict(sweeps=len(lengths), points=len(points), empty_sweeps=int((lengths==0).sum()),
                first_arm_s=m['arm_plans'][0]['t'], last_sweep_s=float(times[-1]),
                wall_supported=len(hits), full_rank=sum(r['rank']==3 for r in hits),
                first_wall=hits[0] if hits else None, last_wall=hits[-1] if hits else None,
                all_wall_fits=hits)


if __name__ == '__main__':
    receipts = {name:inspect(ROOT/name) for name in ('r09-strip-validation-20261218',
                                                    'r09-deficiency-validation-20261218')}
    out = ROOT/'mobile-energy/gocator-study/wall-receipt.json'
    with out.open('x', encoding='utf8') as f:
        json.dump(receipts, f, indent=2)
    print(json.dumps({n:{k:v for k,v in r.items() if k!='all_wall_fits'} for n,r in receipts.items()}, indent=2))
