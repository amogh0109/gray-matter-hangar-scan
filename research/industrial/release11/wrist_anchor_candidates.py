"""Bounded measured-only candidate screening at the recorded R10 parked base."""
import itertools
import json
from pathlib import Path
import time

import numpy as np

from rebuild.r08_mount import attach, TOOL_T_OPTICAL
from rebuild.r08_robot import Robot, STOW, REACH, DECK_Z
from rebuild.r09_plan import PatchMission
from rebuild.r09_robot_pass import _in_frame, _look, obstacles_near, FOCUS
from rebuild.r11_pose_rank import point_plane_factors, rank_candidates
from research.industrial.release11.wrist_rank_bench import JOB, reference, match, digest


def screen(*, calibration_views=False):
    started=time.monotonic()
    ref,stored=reference()
    fixed=JOB/'fixed'/'mission.npz'
    assert digest(fixed)==stored['index_sha256']
    with np.load(fixed,allow_pickle=False) as packet:
        index=dict(packet)
    m=json.loads((JOB/'motion'/'motion.json').read_bytes())
    f=json.loads((JOB/'motion'/'fusion.json').read_bytes())['frames'][0]
    prior_receipt=json.loads(Path('F:/GrayMatter-runs/mobile-energy/gocator-study/wrist-rank-v2.json').read_bytes())
    base=np.array(m['strips'][0]['base'])
    j=np.searchsorted([r['t'] for r in m['estimates']],f['t'],side='right')-1
    q=np.array(m['estimates'][j]['q'])
    prior=np.array(prior_receipt['base_prior']); nuisance=prior_receipt['optical_sigmas']
    first,_=match(f,ref,0,base)
    robot=Robot(tool=attach,tool_T_optical=TOOL_T_OPTICAL)
    nominal=robot.fk(q,base,optical=True)
    mission=PatchMission(index)
    landmarks=obstacles_near(mission,base)
    centers=index['xyz']; normals=index['normals']
    deck=np.r_[base[:2],DECK_Z]
    local=(np.linalg.norm(centers-deck,axis=1)<REACH+np.linalg.norm(TOOL_T_OPTICAL[:3,3])+2.7)
    good=local&(np.linalg.norm(normals,axis=1)>.9)&(index['views']>=2)
    ids=np.flatnonzero(good)
    nw=index['witness_count'][ids]
    valid=np.arange(index['witnesses'].shape[1])[None,:]<nw[:,None]
    witnesses=index['witnesses'][ids][valid].astype(float)
    witness_normals=np.broadcast_to(normals[ids,None,:],index['witnesses'][ids].shape)[valid].astype(float)
    witness_normals/=np.linalg.norm(witness_normals,axis=1,keepdims=True)
    first_view=_in_frame(witnesses,nominal)
    # Retain diverse surface orientation in a bounded candidate set. Aim
    # location and surface normal derive solely from fixed measured patches.
    # Prefer a different normal than the original frame's dominant plane.
    srcdir=nominal[:3,2]
    diverse=1-np.abs(normals[ids]@srcdir)
    distance=np.linalg.norm(centers[ids]-nominal[:3,3],axis=1)
    order=np.argsort(-(diverse+.1)/(1+distance/3),kind='stable')
    # First group favors diverse planes; retain closer alternative planes as
    # a second group so a far normal-rich patch does not exhaust the budget.
    ranked=np.unique(np.r_[ids[order[:128]],ids[np.argsort(distance,kind='stable')[:96]]])
    candidates=[]; records={}
    for i in ranked:
        aim=centers[i].astype(float)
        normal=normals[i].astype(float); normal/=np.linalg.norm(normal)
        if normal@(aim-nominal[:3,3])<0:
            normal=-normal
        # Same nominal focus and stock reach, no fictitious mount or pose.
        for mode,center,direction in (('normal',aim-normal*FOCUS,normal),
                                     ('pivot',nominal[:3,3],aim-nominal[:3,3])):
            target=np.eye(4); orient=_look(nominal[:3,:3],direction)
            if orient is None:
                continue
            target[:3,:3]=orient
            target[:3,3]=center
            if np.linalg.norm(target[:3,3]-deck)>REACH+np.linalg.norm(TOOL_T_OPTICAL[:3,3]):
                continue
            uvw=(witnesses-target[:3,3])@orient
            visible=_in_frame(witnesses,target)
            incidence=np.abs(np.einsum('ij,ij->i',witnesses-target[:3,3],witness_normals))/np.maximum(.001,np.linalg.norm(witnesses-target[:3,3],axis=1))
            visible&=incidence>=.3
            take=np.flatnonzero(visible)
            if len(take)<20:
                continue
            # Positive measured witness projection with a coarse first-depth
            # index to screen known nearer measured returns. Unknown occlusions
            # remain unresolved until a real native frame is captured.
            cell=np.floor(uvw[take,:2]/uvw[take,2:]*160).astype(int)
            _,inverse=np.unique(cell,axis=0,return_inverse=True)
            depth=np.full(inverse.max()+1,np.inf)
            np.minimum.at(depth,inverse,uvw[take,2])
            take=take[uvw[take,2]<=depth[inverse]+.05]
            shared=np.count_nonzero(first_view[take])
            if len(take)<20 or (shared<12 and not calibration_views):
                continue
            fac=point_plane_factors(witnesses[take],witness_normals[take],target,base[:2],.003)
            if len(fac.cells)<12:
                continue
            row=int(index['rows'][i]); key=f'{row}:{mode}'; candidates.append((key,fac))
            records[key]=dict(row=row,mode=mode,aim=aim.tolist(),normal=normal.tolist(),estimated_camera=target.tolist(),
                              projected_witnesses=len(take),shared_first_view=int(shared),
                              normal_eigenvalues=np.linalg.eigvalsh(witness_normals[take].T@witness_normals[take]/len(take)).tolist())
    order=rank_candidates([first],candidates,prior,nuisance,working_lever_m=3.) if candidates else []
    examined=[]; accepted=[]
    stow=robot.trajectory(q,STOW,base,landmarks) if calibration_views else None
    for candidate in itertools.islice((s for s in order if s['improves']),12):
        key=candidate['id']; item=dict(records[key],rank=candidate)
        target=np.array(item['estimated_camera'])
        separate=calibration_views and item['shared_first_view']<12
        goal=robot.ik(target,base,seed=STOW if separate else q,optical=True)
        if goal is None:
            item['outcome']='IK unavailable'
        elif np.max(abs(goal-q))>1. and not calibration_views:
            item['outcome']='outside checked direct strip joint displacement'
        else:
            separate=separate or (calibration_views and np.max(abs(goal-q))>1.)
            if separate and (stow is None or stow['status']!='OK'):
                item['outcome']='no measured-clear departure to stow'
                examined.append(item)
                continue
            path=robot.trajectory(STOW if separate else q,goal,base,landmarks)
            exit_path=robot.trajectory(goal,STOW,base,landmarks) if path['status']=='OK' else None
            item['outcome']=path['status'] if path['status']!='OK' else (exit_path['status'] if exit_path['status']!='OK' else 'MEASURED_CLEAR_PLANNING_ONLY')
            if item['outcome']!='MEASURED_CLEAR_PLANNING_ONLY':
                item['clearance_reason']=(path if path['status']!='OK' else exit_path).get('reason')
            if item['outcome']=='MEASURED_CLEAR_PLANNING_ONLY':
                item.update(goal_q_rad=goal.tolist(),nominal_path_s=path['duration_s'],nominal_stow_s=exit_path['duration_s'],
                            separate_calibration=separate,nominal_departure_stow_s=stow['duration_s'] if separate else 0.)
                accepted.append(item)
        examined.append(item)
        if len(accepted)>=2:
            break
    return dict(scope='measured-map predicted frustum and measured clearance only, no object truth or actual movement',
                measured_map_sha256=stored['index_sha256'],base_estimate=base.tolist(),candidate_rows_tested=len(ranked),
                geometry_candidates=len(candidates),improving_geometry_candidates=sum(r['improves'] for r in order),calibration_views=calibration_views,
                examined=examined,accepted=accepted,wall_s=time.monotonic()-started)


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration-views',action='store_true')
    args=parser.parse_args()
    result=screen(calibration_views=args.calibration_views)
    out=Path('F:/GrayMatter-runs/mobile-energy/gocator-study')/('wrist-anchor-calibration-v4.json' if args.calibration_views else 'wrist-anchor-candidates-v2.json')
    with out.open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2)
    print(json.dumps({k:v for k,v in result.items() if k not in ('examined','accepted')},indent=2))
    print(json.dumps([{k:r[k] for k in ('row','aim','normal_eigenvalues','projected_witnesses','shared_first_view','outcome')}|{'point_sigma':r['rank']['point_worst_std_mm']} for r in result['examined']],indent=2))
