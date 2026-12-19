"""Actual measured R15 reach and ranking CPU diagnostic."""
import hashlib
import json
from pathlib import Path
import time
import argparse
import numpy as np

from rebuild.r14_wrist_support import save,load
from rebuild.r14_wrist_footprint import FootprintMission
from rebuild.r15_wrist_reach import build,ReachFootprintRank
from rebuild.r08_mount import attach,TOOL_T_OPTICAL
from rebuild.r08_robot import Robot,STOW
from rebuild.r09_registration import OdometryPrior
from rebuild.r13_mobile_recovery import DistinctLocalization

ROOT=Path('E:/GrayMatter-runs')
JOBS=[ROOT/name for name in ('r11-da6d226372705d7a381b','r12-continuation-20261218-151524',
                              'r13-restart-20261218-1623','r14-footprint-short-20261218')]

def run():
    parser=argparse.ArgumentParser()
    parser.add_argument('--packet',type=Path,default=ROOT/'r15-wrist-reach-support-test01.npz')
    parser.add_argument('--out',type=Path,default=ROOT/'r15-wrist-reach-test02.json')
    args=parser.parse_args()
    tic=time.monotonic()
    fixed=JOBS[-1]/'fixed'
    raw=(fixed/'run.json').read_bytes()
    manifest=json.loads(raw);sha=hashlib.sha256(raw).hexdigest()
    index=dict(np.load(fixed/'mission.npz',allow_pickle=False))
    mission=FootprintMission(index)
    motion=json.loads((JOBS[-1]/'motion/motion.json').read_bytes())
    pose=np.asarray(motion['launch_fit']['launch_estimate'])
    path=args.packet
    if path.exists():support=load(path,sha)
    else:
        support=build(manifest,index,sha,JOBS,mission,pose)
        save(path,support)
    native_s=time.monotonic()-tic
    mission.set_support(support)
    rank=ReachFootprintRank(mission)
    previous=[]
    for job in JOBS:
        receipt=json.loads((job/'motion/fusion.json').read_bytes())
        for i,f in enumerate(receipt['frames']):
            if f['accepted']:
                metric=rank.estimate(np.asarray(f['estimated_world_T_camera']),occlusion=True)
                previous.append(dict(job=job.name,frame=i,**metric))
    print('Archive pose footprint check complete',flush=True)
    prior=OdometryPrior(pose);active=DistinctLocalization(prior)
    robot=Robot(tool=attach,tool_T_optical=TOOL_T_OPTICAL)
    planning_start=time.monotonic()
    candidate=rank.global_view(robot,pose,STOW,active,prior)
    result=dict(scope='measured planning only',selection=json.loads(str(support.get('selection_stats_json','{}'))),
                probes=len(support['probes']),native_patches=len(np.unique(support['patch_index'])),
                fixed_missing=int((support['fixed_distance_m']>.003).sum()),
                remaining=int((support['distance_m']>.003).sum()),sources=support['archive_sources'],
                previous_views=len(previous),previous_remaining_median=float(np.median([v['missing'] for v in previous])),
                previous_remaining_max=max(v['missing'] for v in previous),previous_useful=sum(rank.useful(v) for v in previous),
                candidate=candidate,previous=previous,native_wall_s=native_s,planning_wall_s=time.monotonic()-planning_start,
                total_wall_s=time.monotonic()-tic)
    with args.out.open('x',encoding='utf8') as f:json.dump(result,f,indent=2)
    print(json.dumps({k:v for k,v in result.items() if k!='previous'},indent=2))

if __name__=='__main__':run()

