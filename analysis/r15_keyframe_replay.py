"""Offline measured-only replay, no evaluation or simulator trajectory inputs."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from scipy.spatial.transform import Rotation
from .r12_wrist_replay import reference
from rebuild.r09_registration import measured_patch,planar_matrix
from rebuild.r09_store import measured
from rebuild.r08_sensor import recover
from rebuild.r15_keyframe_registration import register_depth


def keyframe(job,i,r):
    z,ids=measured(job/'motion',i,r);T=np.asarray(r['estimated_world_T_camera'])
    p=recover(ids[::max(1,len(ids)//5000)],z,T)
    return measured_patch((p-T[:3,3])@T[:3,:3],T)


def run(r13,r14,index,out):
    ref,mode,manifest=reference(r13,index)
    eyes=np.asarray([r['xyz'] for r in manifest['stations']]);margin=manifest['acquisition']['fixture_margin_m']
    result=[]
    for job,indices in ((r13,(31,32,33)),(r14,(0,1,2))):
        root=job/'motion';fusion=json.loads((root/'fusion.json').read_bytes());frames=fusion['frames']
        active=json.loads((root/'motion.json').read_bytes())['active_localization'];cache={}
        for i in indices:
            t=time.monotonic();r=frames[i];a=active[i];raw=np.asarray(r['raw_map_prior']);raw_base=np.asarray(a['raw_pose']);C=np.asarray(r['raw_map_prior_covariance'])
            previous_ids=[j for j in range(i) if frames[j]['accepted']][-8:]
            for j in previous_ids:
                if j not in cache:cache[j]=keyframe(job,j,frames[j])
            keys=[cache[j] for j in previous_ids if cache[j] is not None]
            current,_=measured(root,i,r)
            mode_now=r['registration_mode']
            if mode_now=='track':
                # Reverse the logged accepted correction for exact archival
                # regression only (not a live prediction or solver input).
                c=np.asarray(r['correction']);T=np.asarray(r['estimated_world_T_camera']);prediction=T.copy()
                prediction[:3,3]-=c[:3];prediction[:3,:3]=Rotation.from_rotvec(c[3:]).as_matrix().T@T[:3,:3]
                cov=np.asarray(r['prior_covariance'])
            else:
                prediction=planar_matrix(a['navigation_pose'])@np.linalg.inv(planar_matrix(raw_base))@raw
                cov=None
            T,gate,ids,xyz,stable=register_depth(current,ref,eyes,margin,raw,raw_base,C,mode=mode_now,
                   prediction=prediction,tracking_covariance=cov,previous=keys[-1] if keys else None,keyframes=keys)
            data=dict(job=job.name,frame=i,mode=mode_now,previous_frames=previous_ids,old_accepted=r['accepted'],
                      old_reason=r['reason'],accepted=gate['accepted'],reason=gate['reason'],points=len(ids),
                      old_points=r['points'],stable=stable,old_stable=r['stable_pixels'],
                      before_p90_mm=r.get('held_p90_mm'),after_p90_mm=gate.get('held_p90_mm'),
                      before_nis=r.get('raw_map_innovation_squared'),after_nis=gate.get('raw_map_innovation_squared'),
                      digest_equal=hashlib.sha256(xyz).hexdigest()==r['xyz_sha256'],selected_seed=gate.get('r15_seed_keyframe'),
                      seed_attempts=gate.get('r15_keyframe_training'),wall_s=time.monotonic()-t)
            result.append(data);print(json.dumps(data),flush=True)
    with out.open('x',encoding='utf8') as f:json.dump(dict(reference=mode,frames=result),f,indent=2,allow_nan=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('r13','r14','index','out'):p.add_argument(k,type=Path)
    a=p.parse_args();run(a.r13,a.r14,a.index,a.out)
