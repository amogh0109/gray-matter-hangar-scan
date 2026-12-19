"""Stationary multi-exposure P40 calibration diagnostics from measured rays only."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
from scipy.spatial.transform import Rotation
from rebuild.r08_capture import digest
from rebuild.r08_fixed import correct_pose,transform


def datasets(job,campaign):
    fixed=[]
    for seq in (0,1):
        root=job.parent/f'pass{seq}'
        run=json.loads((root/'run.json').read_bytes())
        fixed.append({r['id']:(root/r['evidence'],r['fit']) for r in run['stations']})
    coarse={}
    initial=campaign[0]
    for root in campaign:
        result=json.loads((root/'result.json').read_bytes())
        for row in result['points']:
            if row.get('calibration_source')=='prior':
                nav=initial/row['evidence']
            elif row.get('calibration_source')=='campaign':
                nav=Path(row['calibration_root'])/row['evidence']
            else:
                nav=root/row['evidence']
            coarse[row['id']]=(nav,row['fit'])
    return fixed,coarse


def common_model(nav,fit):
    """Established first-pass world transform, nominal optical frame."""
    with np.load(nav,allow_pickle=False) as z:
        o,R=correct_pose(z['origin'],z['rotation'],fit)
    return o,R,float(fit['offset_m']),float(fit['scale_ppm'])


def load_observations(nav,fit,base,seed=811):
    if digest(nav)!=fit['measurement_sha256']:
        raise ValueError('Changed measured navigation')
    with np.load(nav,allow_pickle=False) as z:
        ranges=z['ranges']
        choose=np.random.default_rng(seed).choice(ranges.size,250000,replace=False)
        choose=choose[np.isfinite(ranges.ravel()[choose])]
        col,row=np.divmod(choose,ranges.shape[1])
        a,e=z['azimuth'][col],z['elevation'][row]
        u=np.column_stack((np.cos(a)*np.cos(e),np.sin(a)*np.cos(e),np.sin(e)))
        r=ranges.ravel()[choose].astype(float)
        baseline=transform(u*r[:,None]@z['rotation'].T+z['origin'],fit)
    # Classify known building planes using existing measured estimate only.
    planes=np.column_stack((40*np.sign(baseline[:,0]),36*np.sign(baseline[:,1]),np.zeros(len(baseline))))
    difference=baseline-planes
    axis=np.argmin(abs(difference),axis=1)
    ii=np.arange(len(axis))
    o,R,bias,ppm=base
    world_unit=u@R.T
    normal=np.eye(3)[axis]
    incidence=np.sum(normal*world_unit,axis=1)
    good=(abs(difference[ii,axis])<.015)&(abs(incidence)>.15)
    u,r,baseline,normal,incidence,col=[a[good] for a in (u,r,baseline,normal,incidence,col)]
    plane=planes[ii,axis][good]
    radius=(r+bias)/(1+ppm*1e-6)
    points=o+(u@R.T)*radius[:,None]
    angular=r*np.deg2rad(8/3600)*np.sqrt(np.maximum(0,1-incidence**2))
    sigma=np.hypot(.00045*incidence,angular).clip(.00025)
    return dict(points=points,baseline=baseline,normal=normal,plane=plane,
                sigma=sigma,held=(col//32)%5==0)


def residual(points,obs):
    return np.sum(points*obs['normal'],axis=1)-obs['plane']


def apply(points,center,x):
    model=dict(origin=center.tolist(),accepted=True,translation_m=x[:3].tolist(),
               rotation_delta=Rotation.from_rotvec(x[3:6]/30).as_matrix().tolist(),
               offset_m=float(x[6]),scale_ppm=float(x[7]*20000))
    return transform(points,model)


def equations(points,normal,center):
    rel=points-center
    radius=np.linalg.norm(rel,axis=1)
    incidence=np.einsum('ij,ij->i',rel/radius[:,None],normal)
    return np.column_stack((normal,np.cross(rel,normal)/30,incidence,-radius*incidence/50))


def stats(x):
    return np.quantile(np.abs(x)*1000,[.5,.9,.99]).tolist()


def joint_fit(observations,center):
    p=np.concatenate([o['points'][~o['held']] for o in observations])
    n=np.concatenate([o['normal'][~o['held']] for o in observations])
    target=np.concatenate([o['plane'][~o['held']] for o in observations])
    sigma=np.concatenate([o['sigma'][~o['held']] for o in observations])
    A=equations(p,n,center)
    b=np.einsum('ij,ij->i',p,n)-target
    x=np.zeros(8)
    for _ in range(7):
        error=b+A@x
        weight=1/(sigma*np.sqrt(1+(error/(2*sigma))**2)**.5)
        x,_,rank,s=np.linalg.lstsq(A*weight[:,None],-b*weight,rcond=None)
        if rank!=8:
            raise ValueError('Insufficient building-plane constraints')
    return x,float(s[0]/s[-1]),len(p)


def trial(job,roots):
    fixed,coarse=datasets(job,roots)
    results=[]
    for sid in fixed[0]:
        first,second=fixed[0][sid],fixed[1][sid]
        if sid not in coarse:
            raise ValueError('Independent coarse calibration not available')
        base=common_model(*first)
        obs=[load_observations(*item,base) for item in (first,second,coarse[sid])]
        x,condition,n=joint_fit(obs[:2],base[0])
        metrics=[]
        for j,o in enumerate(obs):
            keep=o['held'] if j<2 else np.ones(len(o['held']),bool)
            original=residual(o['baseline'],o)[keep]
            shifted=residual(apply(o['points'],base[0],x),o)[keep]
            same=residual(o['points'],o)[keep]
            metrics.append(dict(points=int(keep.sum()),original_mm=stats(original),
                                common_first_mm=stats(same),joint_mm=stats(shifted),
                                median_delta_mm=float(np.median(abs(shifted))*1000-np.median(abs(original))*1000)))
        results.append(dict(id=sid,translation_mm=float(np.linalg.norm(x[:3])*1000),
                rotation_mrad=float(np.linalg.norm(x[3:6])/30*1000),offset_mm=float(x[6]*1000),
                scale_ppm=float(x[7]*20000),condition=condition,training=n,correction=x.tolist(),metrics=metrics))
        print(sid,'translation',round(results[-1]['translation_mm'],3),
              'held coarse',np.round(metrics[-1]['original_mm'],4),np.round(metrics[-1]['joint_mm'],4),flush=True)
    return results


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('job',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('campaign',nargs='+',type=Path)
    a=p.parse_args()
    start=time.monotonic()
    result=trial(a.job,a.campaign)
    with a.output.open('x',encoding='utf8') as f:
        json.dump(dict(stations=result,wall_s=time.monotonic()-start),f,indent=2)
