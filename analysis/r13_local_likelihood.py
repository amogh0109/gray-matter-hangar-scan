"""Measured-only independent pose-likelihood recheck of R12 failed captures."""
import argparse
import json
from pathlib import Path
import numpy as np
from .r12_wrist_replay import reference
from rebuild.r09_store import measured
from rebuild.r08_optical import local,STRESS
from rebuild.r08_registration import stable_pixels
from rebuild.r09_registration import planar_matrix
from rebuild.r13_registration import independent_map_registration


def run(job,index,out):
    ref,_,m=reference(job,index);eyes=np.array([s['xyz'] for s in m['stations']]);margin=m['acquisition']['fixture_margin_m']
    motion=job/'motion';active=json.loads((motion/'motion.json').read_bytes())['active_localization']
    rows=[]
    for i in (3,11,13,14):
        a=active[i];r=json.loads((motion/'mr130'/f'{i:05d}.json').read_bytes())
        raw=np.array(r['prior']);b=np.array(a['navigation_pose'])
        T=planar_matrix(b)@np.linalg.inv(planar_matrix(a['raw_pose']))@raw
        lever=T[:2,3]-b[:2];J=np.zeros((6,3));J[0,0]=J[1,1]=J[5,2]=1.;J[:2,2]=[-lever[1],lever[0]]
        mount=np.array([np.hypot(.0001,STRESS['mount_translation_sigma_m'])]*3+
                      [np.hypot(.0002,STRESS['mount_rotation_sigma_rad'])]*3)
        C=J@np.asarray(a['navigation_covariance'])@J.T+np.diag(mount**2)
        depth,_=measured(motion,i,r);ids=stable_pixels(depth)
        if len(ids)!=r['stable_pixels']:raise ValueError('Changed measured depth')
        ids=ids[::max(1,len(ids)//45000)];source=local(ids,depth.ravel()[ids])
        _,gate=independent_map_registration(source,ref,T,C,raw,np.asarray(r['raw_map_prior_covariance']),eyes,margin)
        rows.append(dict(frame=i,gate=gate,old_reason=r['reason']))
        print(i,gate['accepted'],gate['reason'],gate.get('held_p90_mm'),gate.get('raw_map_innovation_squared'),flush=True)
    with out.open('x',encoding='utf8') as f:
        json.dump(dict(qualification='Measured-only experimental independent likelihood; no acceptance changes.',frames=rows),f,indent=2)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('job','index','output'):p.add_argument(k,type=Path)
    a=p.parse_args();run(a.job,a.index,a.output)
