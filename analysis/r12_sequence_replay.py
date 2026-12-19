"""Causal measured-only recovery replay over unchanged R11 encoder increments."""
import argparse
import json
from pathlib import Path
import time
import hashlib
import numpy as np

from .r12_wrist_replay import reference
from .r12_encoder_fit import increments
from rebuild.r09_registration import OdometryPrior,planar_matrix,measured_patch
from rebuild.r09_store import measured
from rebuild.r08_optical import STRESS,local
from rebuild.r12_registration import map_update
from rebuild.r12_sensor import register_depth


def camera_covariance(prior,P,T):
    J=prior.jacobian
    base_cov=J[:,:3]@P@J[:,:3].T+(J[:,3:]*prior.sigmas[3:])@(J[:,3:]*prior.sigmas[3:]).T
    lever=T[:2,3]-prior.pose[:2]
    A=np.zeros((6,3));A[0,0]=A[1,1]=A[5,2]=1.;A[:2,2]=[-lever[1],lever[0]]
    mount=np.array([np.hypot(.0001,STRESS['mount_translation_sigma_m'])]*3+
                   [np.hypot(.0002,STRESS['mount_rotation_sigma_rad'])]*3)
    return A@base_cov@A.T+np.diag(mount**2)


def run(job,index,basefile,out,last):
    tick=time.monotonic();ref,mode,report=reference(job,index)
    eyes=np.asarray([r['xyz'] for r in report['stations']]);margin=report['acquisition']['fixture_margin_m']
    base=json.loads(basefile.read_bytes())['estimates'];t=np.array([r['t'] for r in base]);v=np.array([r['pose'] for r in base]);d=increments(v)
    folder=job/'motion';initial=json.loads((folder/'mr130/00070.json').read_bytes())
    cursor=int(np.argmin(abs(t-initial['t'])));assert abs(t[cursor]-initial['t'])<1e-4
    raw=np.array(initial['prior']);final=np.array(initial['estimated_world_T_camera'])
    anchor,P=map_update(v[cursor],raw,final,dict(initial));prior=OdometryPrior(anchor)
    depth,ids=measured(folder,70,initial);ids=ids[::max(1,len(ids)//5000)]
    previous=measured_patch(local(ids,depth.ravel()[ids]),final);keyframes=[previous] if previous else []
    failures=0;rows=[]
    for i in range(71,last+1):
        f=json.loads((folder/'mr130'/f'{i:05d}.json').read_bytes());j=int(np.argmin(abs(t-f['t'])));assert abs(t[j]-f['t'])<1e-4
        for delta in d[cursor:j]:prior.update(delta)
        cursor=j;raw=np.array(f['prior']);pred=planar_matrix(prior.pose)@np.linalg.inv(planar_matrix(v[j]))@raw
        C=camera_covariance(prior,P,pred)
        variance=np.diag(np.asarray(f['prior_covariance'])).copy();variance[:2]=np.maximum(variance[:2],f['uncertainty_m']**2);variance[5]=max(variance[5],f['uncertainty_rad']**2)
        depth,_=measured(folder,i,f);selected_mode='track' if failures==0 else 'relocalize'
        T,gate,ids,xyz,stable=register_depth(depth,ref,eyes,margin,raw,v[j],np.diag(variance),mode=selected_mode,
               prediction=pred,tracking_covariance=C,previous=previous,keyframes=keyframes)
        if stable!=f['stable_pixels']:raise ValueError('Changed measured depth stability')
        if gate['accepted']:
            anchor=np.array(gate['updated_base_estimate']);P=np.array(gate['updated_base_covariance']);prior=OdometryPrior(anchor)
            pick=ids[::max(1,len(ids)//5000)];previous=measured_patch(local(pick,depth.ravel()[pick]),T)
            if previous is not None:keyframes=[*keyframes,previous][-8:]
            failures=0
        else:
            failures+=1
        rows.append(dict(frame=i,mode=selected_mode,accepted=gate['accepted'],reason=gate['reason'],
                         gate=gate,new_points=len(ids),xyz_sha256=hashlib.sha256(xyz).hexdigest(),
                         stable_pixels=stable,failures=failures))
        print(i,selected_mode,gate['accepted'],gate['reason'],gate.get('held_p90_mm'),len(ids),flush=True)
        if failures>=6:break
    result=dict(reference=mode,initial_accepted_anchor=70,frames=rows,accepted=sum(r['accepted'] for r in rows),
                points=sum(r['new_points'] for r in rows),stopped_on_failures=failures>=6,wall_s=time.monotonic()-tick,
                qualification='Causal measured replay of unchanged archived encoder increments. No new motion or truth; alternate controller trajectory unknown.')
    with out.open('x',encoding='utf8') as f:json.dump(result,f,indent=2)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('job','index','basefile','out'):p.add_argument(k,type=Path)
    p.add_argument('--last',type=int,default=90);a=p.parse_args();run(a.job,a.index,a.basefile,a.out,a.last)
