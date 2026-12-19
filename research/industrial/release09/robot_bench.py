"""CPU-only path and isolated arm dynamics check using saved measured R08 records."""
import argparse
import json
from pathlib import Path

import numpy as np

from rebuild.r08_motion import Motion
from rebuild.r08_mount import attach, TOOL_T_OPTICAL
from rebuild.r08_pixels import measured
from rebuild.r08_plan import Mission
from rebuild.r08_robot import Robot, STOW, build
from rebuild.r08_sensor import recover
from rebuild.r09_robot_pass import local_transition, obstacles_near


def bench(job):
    with np.load(job/'mission.npz',allow_pickle=False) as src:
        index = dict(src)
    combined = job/'combined'
    motion = json.loads((combined/'motion.json').read_bytes())
    fusion = json.loads((combined/'fusion.json').read_bytes())
    robot = Robot(tool=attach,tool_T_optical=TOOL_T_OPTICAL)
    accepted = [i for i,frame in enumerate(fusion['frames']) if frame['accepted']]
    picks = [accepted[j] for j in (0,3,7,11,14)]
    results = []
    for i in picks:
        mission = Mission(index)
        observation = motion['observations'][i]
        frame = fusion['frames'][i]
        # Only the controller estimate. The truth-bearing trace is unused.
        estimate = min(motion['estimates'],key=lambda e:abs(e['t']-observation['t']))
        assert abs(estimate['t']-observation['t']) < 1.e-6
        pose = np.array(estimate['pose'])
        q = np.array(estimate['q'])
        choice = next(r['plan'] for r in motion['replans'] if r.get('result')=='planned'
                      and r['plan']['row']==observation['row'])
        z,ids = measured(combined,i,frame)
        registered = np.empty((len(ids),3),'<f4')
        for j in range(0,len(ids),150000):
            block = slice(j,j+150000)
            registered[block] = recover(ids[block],z,np.array(frame['estimated_world_T_camera']))
        confirmed = mission.feedback(choice,frame,registered)
        del z,ids,registered
        trial = local_transition(mission,robot,pose,q,choice,
                                 np.array(frame['estimated_world_T_camera']),{choice['row']})
        if trial is None:
            results.append(dict(frame=i,confirmed=confirmed,status='no local path'))
            continue
        target,direct,back = trial
        obstacles = obstacles_near(mission,pose)
        goal = np.array(direct['samples'][-1]['q'])
        redeploy = robot.trajectory(STOW,goal,pose,obstacles)
        retreat = robot.trajectory(q,STOW,pose,obstacles)
        result = dict(frame=i,confirmed=confirmed,row=target['row'],strip=target['strip'],
                      direct_s=direct['duration_s'],exit_s=back['duration_s'],
                      via_stow_s=retreat['duration_s']+redeploy['duration_s'],
                      via_stow_status=[retreat['status'],redeploy['status']])
        if i==picks[0]:
            # Actual MuJoCo physics for the robot product alone. No uploaded
            # geometry or scans. Planning obstacle screen uses measured XYZ.
            model,data = build(tool=attach,driven=True)
            driver = Motion(model,data)
            state = driver.hold(1.)
            stages = []
            for endpoint in (q,goal,STOW):
                assert state['stationary']
                trajectory = robot.trajectory(state['q'],endpoint,pose,obstacles)
                assert trajectory['status']=='OK',trajectory
                state = driver.execute(trajectory)
                assert state['status']=='OK' and state['stationary'],state
                stages.append(state['t'])
            result['isolated_dynamics'] = dict(stationary=True,times=stages,
                events=len(driver.events),intervals=driver.stats['intervals'],
                steps=driver.stats['steps'],peak_joint_rad_s=driver.stats['peak_joint_rad_s'],
                peak_joint_rad_s2=driver.stats['peak_joint_rad_s2'],
                peak_torque_Nm=driver.stats['peak_torque_Nm'])
        results.append(result)
    print(json.dumps(results,indent=2))


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('sealed_r08_job',type=Path)
    bench(cli.parse_args().sealed_r08_job)
