"""Bounded laboratory kinematics on sealed measurements. No object geometry access."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from scipy.spatial import cKDTree

from rebuild.r08_mount import attach, TOOL_T_OPTICAL
from rebuild.r08_robot import Robot, STOW, build
from rebuild.r08_motion import Motion

def exercise(root):
    start=time.perf_counter()
    def read(name):
        return json.loads((root/name).read_bytes())
    frames=read('fusion.json')['frames']
    stops=read('proposal.json')['stops']
    pose=np.array([f['estimate'] for f in frames])
    xyz=np.fromfile(root/'display.bin',dtype='<f4').reshape(-1,3)
    tree=cKDTree(xyz)
    assert len(stops)==52 and len(pose)==67 and len(xyz)==349891
    robot=Robot(tool=attach,tool_T_optical=TOOL_T_OPTICAL)
    plant=build(tool=attach,driven=True)
    model,data=plant
    import mujoco
    rows=[]
    with (root/'scan.ply').open('rb') as fp:
        off=len(fp.read(512).split(b'end_header\n')[0])+len(b'end_header\n')
        for order,stop in enumerate(stops):
            target=np.array(stop['aim'])
            fp.seek(off+12*stop['row'])
            assert np.array_equal(np.frombuffer(fp.read(12),dtype='<f4'),target)
            # Pick one existing estimated parked base per target, with no optimizer
            # access to actual positions. Independent static bench, no travel replay.
            k=int(np.argmin(np.linalg.norm(pose[:,:2]-target[:2],axis=1)))
            est=pose[k]
            row=dict(row=stop['row'],estimated_frame=k,solutions=0,go=False,returned=False,
                     planning_rejections=[])
            rows.append(row)
            joints=robot.aim(target,est)
            row['solutions']=len(joints)
            for q in joints:
                outbound=robot.trajectory(STOW,q,est,tree)
                if outbound['status']!='OK':
                    row['planning_rejections'].append(outbound['reason'])
                    continue
                reverse=robot.trajectory(q,STOW,est,tree)
                if reverse['status']!='OK':
                    row['planning_rejections'].append(reverse['reason'])
                    continue
                # Reinitialize only between independent test cases.
                mujoco.mj_resetData(model,data)
                from rebuild.r08_robot import set_q
                set_q(model,data,STOW)
                driver=Motion(model,data,seed=127+order)
                row['nominal_q']=q.tolist()
                result=driver.execute(outbound)
                row['go']=result['status']=='OK'
                if row['go']:
                    eye=robot.fk(result['q'],est,optical=True)
                    p=eye[:3,:3].T@(target-eye[:3,3])
                    row['estimated_aim_in_optical_m']=p.tolist()
                    result=driver.hold(1.5)
                    if result['status']=='OK':
                        result=driver.execute(reverse)
                    row['returned']=result['status']=='OK'
                row.update(hold=result['reason'],stats=driver.stats,events=driver.events)
                break
    return dict(source={s:hashlib.sha256((root/s).read_bytes()).hexdigest() for s in
                        ('fusion.json','proposal.json','display.bin')},scope='independent parked component bench only',
                cases=len(rows),ik=sum(bool(r['solutions']) for r in rows),
                planned=sum('stats' in r for r in rows),settled=sum(r['go'] for r in rows),
                returned=sum(r['returned'] for r in rows),seconds=time.perf_counter()-start,rows=rows)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('result',type=Path)
    p.add_argument('report',type=Path)
    args=p.parse_args()
    if args.report.resolve().is_relative_to(args.result.resolve()):
        raise ValueError('Use separate report destination')
    report=exercise(args.result)
    with args.report.open('x') as f:
        json.dump(report,f,allow_nan=False,indent=2)
    print({k:v for k,v in report.items() if k not in ('rows','source')})
