"""CPU continuation audit and distinct candidate screen from measured records only."""
from collections import Counter
import hashlib
import json
from pathlib import Path
import time

import numpy as np

from rebuild.r08_robot import Robot, STOW
from rebuild.r08_mount import attach, TOOL_T_OPTICAL
from rebuild.r08_registration import Reference
from rebuild.r08_sensor import recover
from rebuild.r09_registration import OdometryPrior, rotation2
from rebuild.r09_store import measured
from rebuild.r11_active_localization import observed_factor
from rebuild.r13_mobile_recovery import DistinctBudget, DistinctMission, DistinctLocalization


RUN=Path('E:/GrayMatter-runs/r12-continuation-20261218-151524')
REF=Path('E:/GrayMatter-runs/r12-registration-forensic01/reference.npy')


def read(path):return json.loads(path.read_bytes())


def replay_policy(m):
    p=DistinctBudget();pending=0;result=[]
    for r in m['recovery_policy']:
        pending+=r['new_wrist_voxels']
        novel=r['accepted'] and bool(r['confirmed'] or pending>=25)
        if novel:pending=0
        if r['recovery']:p.recoveries+=1
        entry=p.outcome(capture=r['capture'],accepted=r['accepted'],novel=novel,weak=r['weak'],recovery=r['recovery'],reason=r['reason'])
        entry['pending_voxels']=pending;entry['row']=r['row'];result.append(entry)
    # Recorded last search was empty, not a dispatched fourth recovery.
    p.empty_searches+=1
    assert p.recoveries==3 and p.rejects==2 and not p.stop()
    return result,dict(recoveries=p.recoveries,empty_searches=p.empty_searches,rejects=p.rejects,
                       no_progress=p.no_progress,stop=p.stop())


def run():
    started=time.monotonic();m=read(RUN/'motion/motion.json');f=read(RUN/'motion/fusion.json')['frames']
    req=read(RUN/'motion/request.json'); rr=read(RUN/'r12-request.json')
    ref=Reference.__new__(Reference);ref.index=np.load(REF,mmap_mode='r',allow_pickle=False)
    assert hashlib.sha256(ref.index).hexdigest()==rr['index_sha256']
    mp=RUN/'fixed/mission.npz'
    assert hashlib.sha256(mp.read_bytes()).hexdigest()==req['index_sha256']
    with np.load(mp,allow_pickle=False) as z:mission=DistinctMission(dict(z))
    estimates=m['estimates'];tt=np.array([r['t'] for r in estimates]);rawposes=np.array([r.get('raw_pose',r['pose']) for r in estimates])
    raw=OdometryPrior(rawposes[0]);active=DistinctLocalization(raw)
    pos=0;anchors=[]
    for i,(frame,a) in enumerate(zip(f,m['active_localization'])):
        k=int(np.argmin(abs(tt-frame['t'])));assert abs(tt[k]-frame['t'])<1e-6
        for j in range(pos,k):
            b,c=rawposes[j],rawposes[j+1];ang=c[2]-b[2]
            raw.update([*(rotation2(b[2]).T@(c[:2]-b[:2])),np.arctan2(np.sin(ang),np.cos(ang))])
        pos=k
        assert np.allclose(raw.pose,rawposes[k],atol=2e-7)
        if frame['accepted']:
            anchor=np.array(frame['updated_base_estimate']);P=np.array(frame['updated_base_covariance'])
            np.testing.assert_allclose(anchor,a['navigation_pose'],atol=1e-8)
            np.testing.assert_allclose(P,a['navigation_covariance'],atol=1e-12)
            depth,pixels=measured(RUN/'motion',i,frame)
            pick=pixels[np.linspace(0,len(pixels)-1,min(len(pixels),16000),dtype=int)]
            T=np.array(frame['estimated_world_T_camera']);world=recover(pick,depth,T)
            factor=observed_factor(world,ref,T,anchor)
            active.observe(raw,T,factor)
            mission.seen.append(world[::4].copy())
            anchors.append(dict(i=i,anchor=a['anchor_count'],factor=factor is not None))
        else:
            active.observe(raw,np.array(m['observations'][i]['estimated_world_T_camera']),None)
    for j in range(pos,len(rawposes)-1):
        b,c=rawposes[j],rawposes[j+1];ang=c[2]-b[2]
        raw.update([*(rotation2(b[2]).T@(c[:2]-b[:2])),np.arctan2(np.sin(ang),np.cos(ang))])
    # Restore only actual attempted plan geometry from ordered action logs.
    # Do not assume old scene truth or invent timestamps for S300 sweeps.
    plans=[r['plan'] for r in m['replans'] if isinstance(r.get('plan'),dict)]
    pending=list(plans)
    for row in m['recovery_policy']:
        for j,plan in enumerate(pending):
            if plan['row']==row['row']:
                pending=pending[j+1:];break
        else:raise ValueError('Recorded feedback lacks planned geometry')
        if row['recovery']:
            active.attempted.add((plan['row'],*nav_grid(plan['xy'])))
        if not row['accepted'] or (not row['confirmed'] and not row['new_wrist_voxels']):
            mission.failed.append((np.array(plan['xy']),np.array(plan['aim']),plan['yaw'],plan.get('localization_camera')))
    terminal=np.array(estimates[-1]['pose']);raw.pose=terminal.copy()
    robot=Robot(tool=attach,tool_T_optical=TOOL_T_OPTICAL)
    job=active.choose(mission,robot,raw,terminal)
    if job is not None:assert not mission.repeated(job)
    replay,end=replay_policy(m)
    return dict(scope='actual measured R12 metadata and fixed map + sampled native wrist factors; planning screen only',
                exposures=len(f),accepted=sum(r['accepted'] for r in f),anchors=anchors,
                failed_reasons=dict(Counter(r['reason'] for r in m['recovery_policy'] if not r['accepted'])),
                original_terminal_policy=m['recovery_policy'][-1],policy_replay=replay,corrected_terminal_accounting=end,
                candidate_search=active.search_log[-1],candidate=job,
                planning_limit='Static measured safe graph and sampled actual new wrist landmarks; no unsynchronized S300 replay or physical execution.',
                wall_s=time.monotonic()-started)


def nav_grid(xy):
    from rebuild.r08_plan import _grid
    return tuple(map(int,_grid(np.asarray(xy))))


if __name__=='__main__':
    result=run();out=Path('F:/GrayMatter-runs/mobile-energy/r12-continuation-recovery-check.json')
    with out.open('x',encoding='utf8') as f:json.dump(result,f,indent=2)
    print(json.dumps({k:v for k,v in result.items() if k not in ('anchors','policy_replay','candidate')},indent=2))
    if result['candidate']:
        c=result['candidate'];print(json.dumps({k:c[k] for k in ('row','aim','xy','yaw','travel_m','predicted_normal_separation_deg','localization_prediction')},indent=2))
