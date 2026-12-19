"""CPU measured-only R14 support and footprint planning check."""
import hashlib
import json
from pathlib import Path
import time

import numpy as np

from rebuild.r08_mount import attach, TOOL_T_OPTICAL
from rebuild.r08_robot import Robot, STOW
from rebuild.r09_registration import OdometryPrior
from rebuild.r13_mobile_recovery import DistinctLocalization
from rebuild.r14_wrist_support import load, _slope_bounds
from rebuild.r14_wrist_footprint import FootprintMission, FootprintRank


ROOT=Path('E:/GrayMatter-runs')
JOBS=[ROOT/name for name in ('r11-da6d226372705d7a381b','r12-continuation-20261218-151524','r13-restart-20261218-1623')]


def run():
    tic=time.monotonic();fixed=JOBS[0]/'fixed';mp=fixed/'run.json';sha=hashlib.sha256(mp.read_bytes()).hexdigest()
    support=load(ROOT/'r14-wrist-support-test01.npz',sha)
    mission=FootprintMission(dict(np.load(fixed/'mission.npz',allow_pickle=False)));mission.set_support(support)
    rank=FootprintRank(mission)
    previous=[]
    for job in JOBS:
        receipt=json.loads((job/'motion/fusion.json').read_bytes())
        for i,f in enumerate(receipt['frames']):
            if f['accepted']:
                T=np.asarray(f['estimated_world_T_camera']);metric=rank.estimate(T,occlusion=True)
                previous.append(dict(job=job.name,frame=i,**metric))
    motion=json.loads((JOBS[-1]/'motion/motion.json').read_bytes())
    pose=np.asarray(motion['launch_fit']['launch_estimate'])
    raw=OdometryPrior(pose);active=DistinctLocalization(raw);robot=Robot(tool=attach,tool_T_optical=TOOL_T_OPTICAL)
    candidate=rank.global_view(robot,pose,STOW,active,raw)
    if candidate:
        assert rank.useful(candidate['footprint'])
    lo,hi=_slope_bounds()
    result=dict(scope='actual fixed native and archived wrist support; candidate IK/clearance planning only',
                probes=len(support['probes']),fixed_missing=int((support['fixed_distance_m']>.003).sum()),
                remaining=int((support['distance_m']>.003).sum()),sources=support['archive_sources'],
                native_slope_bounds=[lo.tolist(),hi.tolist()],previous_views=len(previous),
                previous_remaining_median=float(np.median([x['missing'] for x in previous])),
                previous_remaining_max=max(x['missing'] for x in previous),
                previous_useful=sum(rank.useful(x) for x in previous),candidate=candidate,
                previous=previous,wall_s=time.monotonic()-tic)
    out=ROOT/'r14-wrist-footprint-test03.json'
    with out.open('x',encoding='utf8') as f:json.dump(result,f,indent=2)
    print(json.dumps({k:v for k,v in result.items() if k not in ('previous','candidate')},indent=2))
    if candidate:print(json.dumps({k:candidate[k] for k in ('row','xy','yaw','aim','travel_m','footprint','footprint_candidates')},indent=2))


if __name__=='__main__':run()
