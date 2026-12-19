"""Read-only physics replay. No acquisition, controller, registration or scoring."""
import hashlib
import json
import math
from pathlib import Path
from time import perf_counter

import numpy as np

from .mobile_physics import scene
from .mobile_profiles import REFERENCE
from .mobile_sweep import Sweep


def audit(run, object_path):
    start = perf_counter()
    mobile = json.loads((run/'mobile.json').read_text(encoding='utf8'))
    fixed = json.loads((run/'run.json').read_text(encoding='utf8'))
    trace = mobile.get('sweep', {}).get('trace')
    if trace:
        raw = run/'mobile-physics-motion.bin'
        with raw.open('rb') as fp:
            if hashlib.file_digest(fp,'sha256').hexdigest() != trace['sha256']:
                raise ValueError('Trace digest mismatch')
        rows = np.memmap(raw, mode='r', dtype=[('t','<f8'),('q','<7f8'),
                                               ('margin','<f8'),('result','u1')])
        if len(rows) != trace['rows'] or rows['result'][0] != 0:
            raise ValueError('Invalid trace length or first row')
        if np.any(np.abs(np.diff(rows['t'])-.005)>1e-9):
            raise ValueError('Nonconsecutive physics records')
        if np.any(rows['result'][1:-1] > 2):
            raise ValueError('Trace continued after stop')
        xy = trace['base_xyz'][:2]
        quat = trace['base_quat']
        yaw = 2*math.atan2(quat[3],quat[0])
        times,q = rows['t'],rows['q']
        source = 'integrated step endpoints, last row attempted'
    else:
        records = mobile['trajectory']
        xy, yaw = records[0]['xy'],records[0]['yaw']
        times = np.array([p['time'] for p in records])
        q = np.column_stack((np.array([p['xy'] for p in records])-xy,
                             np.unwrap([p['yaw'] for p in records])-yaw,
                             [p['wheels'] for p in records]))
        source = 'rounded replay interpolation only, intermediate integrator steps unavailable'
    with object_path.open('rb') as fp:
        checksum = hashlib.file_digest(fp,'sha256').hexdigest()
    seats = {}
    m,d = scene(object_path,xy,yaw,layout=fixed['layout'],seed=fixed['native_seed'],
                expected_ids=[s['id'] for s in fixed['stations']],
                instrument=fixed['model'],support_audit=seats,
                mobile_profile=fixed.get('mobile_profile',REFERENCE))
    if seats:
        old = json.loads((run/'mobile-physics-seating.json').read_text(encoding='utf8'))
        if not seats['verified'] or seats['planned_seating'] != old['planned_seating']:
            raise ValueError('Fixture evidence mismatch')
    guard = Sweep(m,d)
    if guard.launch(d):
        raise ValueError('Launch in contact')
    ready = perf_counter()
    events,holds = [],[]
    for i in range(1,len(times)):
        events,holds,_ = guard.check(q[i-1],q[i],float(times[i-1]),float(times[i]))
        if trace:
            code = 3 if events else 4 if holds else 1 if guard.margin>0 else 2
            if (rows['result'][i] != code or
                    not math.isclose(rows['margin'][i],guard.margin,abs_tol=1e-9)):
                raise ValueError(f'Sweep mismatch in row {i}')
        if events or holds:
            break
    elapsed = perf_counter()-ready
    return dict(run=run.name, source=source, object_file_sha256=checksum,
                layout=fixed['layout'], seats=len(seats.get('planned_seating',[])),
                records=len(times), seconds=float(times[-1]), sweep=guard.stats,
                collisions=events, holds=holds, setup_wall_s=ready-start, check_wall_s=elapsed,
                all_intervals_checked=guard.stats['intervals']==len(times)-1)


if __name__ == '__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('object_path',type=Path)
    args=parser.parse_args()
    print(json.dumps(audit(args.run,args.object_path),indent=2,allow_nan=False))
