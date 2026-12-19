"""Read-only measured archive check of the production R11 candidate selector."""
import json
from pathlib import Path
import time

import numpy as np

from rebuild import r08_plan as nav
from rebuild.r08_mount import attach, TOOL_T_OPTICAL
from rebuild.r08_robot import Robot, STOW
from rebuild.r08_sensor import recover
from rebuild.r09_plan import PatchMission
from rebuild.r09_registration import OdometryPrior, rotation2
from rebuild.r09_store import measured
from rebuild.r11_active_localization import ActiveLocalization, observed_factor, transit
from research.industrial.release11.base_wrist_candidates import replay_navigation
from research.industrial.release11.wrist_rank_bench import JOB, reference, digest


def run():
    start = time.monotonic()
    ref, receipt = reference()
    fixed = JOB/'fixed'/'mission.npz'
    assert digest(fixed)==receipt['index_sha256']
    with np.load(fixed,allow_pickle=False) as z:
        mission = PatchMission(dict(z))
    motion = json.loads((JOB/'motion'/'motion.json').read_bytes())
    frame = json.loads((JOB/'motion'/'fusion.json').read_bytes())['frames'][0]
    assert frame['accepted']
    navigation = replay_navigation(mission,motion)
    raw = OdometryPrior(motion['launch_fit']['initial'])
    active = ActiveLocalization(raw)
    for record in motion['estimates']:
        if record['t']>frame['t']:
            break
        pose = np.array(record['pose'])
        shift = rotation2(raw.pose[2]).T@(pose[:2]-raw.pose[:2])
        yaw = np.arctan2(np.sin(pose[2]-raw.pose[2]),np.cos(pose[2]-raw.pose[2]))
        raw.update([*shift,yaw])
    camera = np.array(frame['estimated_world_T_camera'])
    z,ids = measured(JOB/'motion',0,frame)
    ids = ids[np.linspace(0,len(ids)-1,min(16000,len(ids)),dtype=int)]
    factor = observed_factor(recover(ids,z,camera),ref,camera,raw.pose)
    assert factor is not None
    baseline = active.observe(raw,camera,factor)
    robot = Robot(tool=attach,tool_T_optical=TOOL_T_OPTICAL)
    before = raw.jacobian.copy()
    choice = active.choose(mission,robot,raw,raw.pose)
    assert choice is not None and choice['travel_m']>=1.
    np.testing.assert_array_equal(raw.jacobian,before)
    i = np.flatnonzero(mission.rows==choice['row'])
    assert len(i)==1
    np.testing.assert_array_equal(mission.index['xyz'][i[0]],choice['aim'])
    path = np.array(choice['path'])
    assert mission.safe()[tuple(nav._grid(path).T)].all()
    np.testing.assert_array_equal(transit(raw,path,choice['yaw']).shape,(3,7))
    return dict(scope='Measured archive host-only, prospective route, no new capture',
                fixed_sha256=receipt['index_sha256'],navigation=navigation,
                starting_pose=raw.pose.tolist(),actual_factor_cells=len(factor.cells),
                baseline=baseline,proposed=choice,wall_s=time.monotonic()-start)


if __name__=='__main__':
    result = run()
    import sys
    target = Path(sys.argv[1])
    with target.open('x',encoding='utf8') as out:
        json.dump(result,out,indent=2)
    print(json.dumps({k:v for k,v in result.items() if k!='proposed'},indent=2))
    print('Selected measured row',result['proposed']['row'], 'travel m',result['proposed']['travel_m'],
          'conditional point sigma mm',result['proposed']['localization_prediction']['final_point_std_mm'])
