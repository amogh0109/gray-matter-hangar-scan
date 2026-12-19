"""Measured-only bounded base/arm relocalization candidate screen, CPU only."""
import json
import math
from pathlib import Path
import shutil
import time

import numpy as np

from rebuild import r08_plan as nav
from rebuild.r08_mount import attach, TOOL_T_OPTICAL
from rebuild.r08_robot import Robot, STOW, REACH, DECK_Z
from rebuild.r09_plan import PatchMission
from rebuild.r09_registration import OdometryPrior, rotation2
from rebuild.r09_robot_pass import _in_frame, _look, obstacles_near, FOCUS
from rebuild.r11_pose_rank import point_plane_factors, moving_summary
from research.industrial.release11.wrist_rank_bench import JOB, reference, match, digest


def transit(odometry, path, goal_yaw):
    """Sensitivity of a hypothetical turn-then-translate graph route.

    Wheel gains are persistent. Actual executed controller increments MUST
    replace these planned increments for a real estimate. No physics state.
    """
    angle=math.atan2(math.sin(goal_yaw-odometry.pose[2]),math.cos(goal_yaw-odometry.pose[2]))
    odometry.update([0.,0.,angle])
    for point in path:
        world=np.asarray(point)-odometry.pose[:2]
        local=rotation2(odometry.pose[2]).T@world
        odometry.update([*local,0.])
    return odometry.jacobian.copy()


def witnessed_factor(witnesses,normals,T,base):
    p=(witnesses-T[:3,3])@T[:3,:3]
    visible=_in_frame(witnesses,T)
    incidence=np.abs(np.einsum('ij,ij->i',witnesses-T[:3,3],normals))/np.maximum(.001,np.linalg.norm(witnesses-T[:3,3],axis=1))
    take=np.flatnonzero(visible&(incidence>=.3))
    if len(take)<30:
        return None,None
    # Measured nearest-depth witness index only; unknown occlusion is still
    # possible and actual native measurements must validate the view.
    bins=np.floor(p[take,:2]/p[take,2:]*160).astype(int)
    _,inv=np.unique(bins,axis=0,return_inverse=True)
    near=np.full(inv.max()+1,np.inf)
    np.minimum.at(near,inv,p[take,2])
    take=take[p[take,2]<=near[inv]+.05]
    if len(take)<30:
        return None,None
    factor=point_plane_factors(witnesses[take],normals[take],T,base[:2],.003)
    if len(factor.cells)<20:
        return None,None
    scatter=normals[take].T@normals[take]/len(take)
    return factor,dict(witnesses=len(take),normal_eigenvalues=np.linalg.eigvalsh(scatter).tolist(),
                       dominant_normal=np.linalg.eigh(scatter)[1][:,-1].tolist())


def replay_navigation(mission,m):
    z=np.load(JOB/'motion'/'s300.npz',allow_pickle=False)
    pts,n=z['points'],z['lengths']
    e=m['estimates'][:len(n)-1]
    t=np.array([r['t'] for r in e])
    assert len(m['strips'])==1 and abs(t[0]-1.)<1e-6 and np.allclose(np.diff(t),.1,atol=1e-6)
    assert t[-1]<m['arm_plans'][0]['t'] and n.sum()==len(pts)
    poses=[m['launch_fit']['initial']]+[r['pose'] for r in e]
    ends=np.r_[0,np.cumsum(n)]
    before=int(mission.occupied.sum())
    # Reuse normal navigation occupancy updates on the recorded chronological
    # sensor evidence. Sweep times inferred only from verified one-approach log.
    for i,p in enumerate(poses):
        mission.observe(p,pts[ends[i]:ends[i+1]])
    return dict(sweeps=len(n),new_occupied_cells=int(mission.occupied.sum())-before)


def run(*,expanded=False,wider=False):
    tic=time.monotonic()
    ref,stored=reference()
    fixed=JOB/'fixed'/'mission.npz'
    assert digest(fixed)==stored['index_sha256']
    with np.load(fixed,allow_pickle=False) as z:
        index=dict(z)
    m=json.loads((JOB/'motion'/'motion.json').read_bytes())
    f=json.loads((JOB/'motion'/'fusion.json').read_bytes())['frames'][0]
    prior_receipt=json.loads(Path('F:/GrayMatter-runs/mobile-energy/gocator-study/wrist-rank-v2.json').read_bytes())
    base=np.array(m['strips'][0]['base']); prior=np.array(prior_receipt['base_prior']); nuisance=prior_receipt['optical_sigmas']
    first,_=match(f,ref,0,base)
    robot=Robot(tool=attach,tool_T_optical=TOOL_T_OPTICAL)
    j=np.searchsorted([r['t'] for r in m['estimates']],f['t'],side='right')-1
    q=np.array(m['estimates'][j]['q']); initial_T=robot.fk(q,base,optical=True)
    mission=PatchMission(index)
    sensing=replay_navigation(mission,m)
    safe=mission.safe(); routes=nav.route(safe,base)
    if routes is None:
        return dict(status='HOLD_START_UNSUPPORTED',recorded_sensing=sensing)
    stow=robot.trajectory(q,STOW,base,obstacles_near(mission,base))
    if stow['status']!='OK':
        return dict(status='HOLD_DEPARTURE_STOW',reason=stow['reason'],recorded_sensing=sensing)
    costs=routes[1]
    center=index['xyz']; n=index['normals']
    planar_dist=np.linalg.norm(center[:,:2]-base[:2],axis=1)
    support=(planar_dist<=(16. if wider else (10. if expanded else 8.)))&(center[:,2]<4.)&(np.linalg.norm(n,axis=1)>.9)&(index['views']>=2)
    ids=np.flatnonzero(support)
    mask=np.arange(index['witnesses'].shape[1])[None,:]<index['witness_count'][ids,None]
    witnesses=index['witnesses'][ids][mask].astype(float)
    normals=np.broadcast_to(n[ids,None,:],index['witnesses'][ids].shape)[mask].astype(float)
    normals/=np.linalg.norm(normals,axis=1,keepdims=True)
    # Prioritize spatially nearby nonparallel orientations relative to the
    # actual scanner viewing axis, never scoring-derived deficit locations.
    diversity=1-np.abs(n[ids]@initial_T[:3,2])
    order=np.argsort(-(diversity+.12)/(1+planar_dist[ids]/4),kind='stable')
    aims=ids[order[:(200 if wider else (250 if expanded else 100))]]
    if wider:
        # Add independent near-horizontal surface normal candidates to the
        # bounded set, so a stronger but costlier pose anchor can outrank a
        # repeat oversampling of the closest dominant plane.
        side=np.abs(n[ids,2])
        diversity_order=np.argsort(side+.018*planar_dist[ids],kind='stable')[:80]
        aims=np.unique(np.r_[aims,ids[diversity_order]])
    wheel=OdometryPrior(base).sigmas[3:]
    J0=OdometryPrior(base).jacobian.copy()
    candidates=[]
    for i in aims:
        aim=center[i].astype(float)
        cells=np.unique(nav._grid(aim[:2]+mission.ring),axis=0)
        cells=cells[((cells>=0)&(cells<np.array(nav.SHAPE))).all(1)]
        c=costs[tuple(cells.T)]
        ok=np.isfinite(c)&(c>=1.)&(c<=(14. if wider else (8. if expanded else 6.)))
        cells,c=cells[ok],c[ok]
        if not len(cells):
            continue
        xy=cells*nav.STEP-nav.HALF
        # Naturally aligned nominal depth camera eye and alternate approach
        # centers. Prefer stock focus and plausible arm reach from each floor cell.
        origin=np.column_stack((xy,np.full(len(xy),DECK_Z)))
        direction=aim-origin
        direction/=np.linalg.norm(direction,axis=1,keepdims=True)
        normal=n[i].astype(float); normal/=np.linalg.norm(normal)
        orient=normal[None,:]*np.where(direction@normal>=0,1.,-1.)[:,None]
        configurations=[(orient,FOCUS)]
        if expanded:
            configurations.extend(((direction,FOCUS),(direction,1.7),(orient,1.7)))
        for facing,standoff in configurations:
            eye=aim-facing*standoff
            reachable=np.linalg.norm(eye-origin,axis=1)<=REACH+np.linalg.norm(TOOL_T_OPTICAL[:3,3])
            # Pick nearby viable base centers per measured aim, retaining
            # a second spatially separated approach where possible.
            score=np.linalg.norm(eye-origin,axis=1)+.12*c
            score[~reachable]=np.inf
            chosen=[]
            for k in np.argsort(score,kind='stable'):
                if not np.isfinite(score[k]):
                    break
                if expanded and any(np.linalg.norm(xy[k]-xy[h])<.8 for h in chosen):
                    continue
                chosen.append(k)
                if len(chosen)==2:
                    break
            for k in chosen:
                yaw=float(np.arctan2(aim[1]-xy[k,1],aim[0]-xy[k,0]))
                pose=np.r_[xy[k],yaw]
                rotation=_look(initial_T[:3,:3],facing[k])
                if rotation is None:
                    continue
                T=np.eye(4); T[:3,:3]=rotation; T[:3,3]=eye[k]
                fac,geometry=witnessed_factor(witnesses,normals,T,pose)
                if fac is None:
                    continue
                path=nav.extract(routes,cells[k])
                od=OdometryPrior(base)
                J1=transit(od,path,yaw)
                result=moving_summary([first,fac],[J0,J1],prior,wheel,nuisance,working_lever_m=3.)
                record=dict(row=int(index['rows'][i]),aim=aim,base=pose,cell=cells[k],path=path,distance_m=float(c[k]),
                            camera=T,geometry=geometry,prediction=result,factor=fac,J=J1)
                candidates.append(record)
    candidates.sort(key=lambda c:c['prediction']['final_point_std_mm'])
    inspected=[]; accepted=[]
    attempt=candidates[:24]
    if expanded:
        diverse=sorted(candidates,key=lambda c:abs(np.array(c['geometry']['dominant_normal'])@initial_T[:3,2]))
        # Ensure high-normal-diversity candidates get an independent chance,
        # while maintaining cap on expensive UR12e IK and sweep planning.
        attempt=list({id(c):c for c in [*attempt,*diverse[:24]]}.values())
    for item in attempt:
        pose=item['base']; T=item['camera']; lm=obstacles_near(mission,pose)
        goal=robot.ik(T,pose,seed=STOW,optical=True)
        report={k:v for k,v in item.items() if k not in ('factor','J')}
        if goal is None:
            report['outcome']='IK unavailable'
        else:
            deploy=robot.trajectory(STOW,goal,pose,lm)
            retract=robot.trajectory(goal,STOW,pose,lm) if deploy['status']=='OK' else None
            if deploy['status']=='OK' and retract['status']=='OK':
                report.update(outcome='MEASURED_CLEAR_PLANNING_ONLY',q=goal.tolist(),
                              deploy_s=deploy['duration_s'],retract_s=retract['duration_s'])
                item['goal_q']=goal; item['deploy_s']=deploy['duration_s']; item['retract_s']=retract['duration_s']
                accepted.append(item)
            else:
                report.update(outcome='HOLD',reason=(deploy if deploy['status']!='OK' else retract)['reason'])
        inspected.append(report)
        if len(accepted)>=6 and not expanded:
            break
    # Test inter-base paths among measured-clear candidate views. Both
    # must be genuinely distinct by base spacing / observed normal evidence.
    pairs=[]
    for a in accepted:
        route_a=nav.route(safe,a['base'])
        for b in accepted:
            if a is b or np.linalg.norm(a['base'][:2]-b['base'][:2])<1.:
                continue
            normal_angle=float(np.rad2deg(np.arccos(np.clip(abs(np.array(a['geometry']['dominant_normal'])@b['geometry']['dominant_normal']),0,1))))
            distance=route_a[1][tuple(b['cell'])]
            if not np.isfinite(distance) or distance>(14. if wider else (8. if expanded else 6.)):
                continue
            path=nav.extract(route_a,b['cell'])
            od=OdometryPrior(base); first_j=transit(od,a['path'],a['base'][2]); second_j=transit(od,path,b['base'][2])
            prediction=moving_summary([first,a['factor'],b['factor']],[J0,first_j,second_j],prior,wheel,nuisance,working_lever_m=3.)
            pairs.append(dict(first_row=a['row'],second_row=b['row'],first_base=a['base'],second_base=b['base'],
                              path_between=path,distance_between_m=float(distance),normal_angle_deg=normal_angle,
                              second_single_point_std_mm=b['prediction']['final_point_std_mm'],prediction=prediction))
    pairs.sort(key=lambda p:p['prediction']['final_point_std_mm'])
    available=shutil.disk_usage(Path('F:/GrayMatter-runs')).free
    return dict(status='CONDITIONAL_PLANNING_ONLY',scope='measured static map, recorded S300 estimate replay, product kinematics; no movement or new acquisition',
                current_base=base,recorded_sensing=sensing,source_map_sha256=stored['index_sha256'],aim_rows=len(aims),
                projected_candidates=len(candidates),inspected=inspected,measured_clear=len(accepted),expanded=expanded,wider=wider,
                feasible_meter_baseline_pairs=len(pairs),pairs_over_20deg=sum(p['normal_angle_deg']>=20. for p in pairs),
                max_normal_separation_pair=max(pairs,key=lambda p:p['normal_angle_deg']) if pairs else None,
                best_pairs=pairs[:4],departure_stow_s=stow['duration_s'],
                wheel_gain_sigma=wheel,storage_free_F_bytes=available,native_two_frame_bytes=2*2*2448*2048*4,
                r10_base_guard_bytes=8*(1<<30)+116_000_000,wall_s=time.monotonic()-tic)


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--expanded',action='store_true')
    parser.add_argument('--wider',action='store_true')
    args=parser.parse_args()
    result=run(expanded=args.expanded or args.wider,wider=args.wider)
    def convert(x):
        if isinstance(x,np.ndarray): return x.tolist()
        if isinstance(x,np.generic): return x.item()
        raise TypeError(type(x))
    out=Path('F:/GrayMatter-runs/mobile-energy/gocator-study')/('base-wrist-candidates-wider.json' if args.wider else ('base-wrist-candidates-pairs.json' if args.expanded else 'base-wrist-candidates.json'))
    with out.open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2,default=convert,allow_nan=False)
    print(json.dumps({k:v for k,v in result.items() if k not in ('inspected','best_pairs')},indent=2,default=convert))
    print(json.dumps([dict(row=x['row'],base=x['base'],distance=x['distance_m'],point_sigma=x['prediction']['final_point_std_mm'],
                           normal=x['geometry']['dominant_normal'],outcome=x['outcome'],reason=x.get('reason')) for x in result.get('inspected',[])],indent=2,default=convert))
    print(json.dumps(result.get('best_pairs',[])[:1],indent=2,default=convert))
