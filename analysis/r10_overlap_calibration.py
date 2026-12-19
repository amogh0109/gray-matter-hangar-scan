"""Held-out, measurement-only test of stationary cross-head calibration."""
import argparse
import json
from pathlib import Path
import time

import numpy as np

from rebuild import r08_compact as compact
from rebuild.r09_density_probe import neighborhoods
from rebuild.r08_capture import digest
from analysis.r10_station_calibration import (datasets, common_model, load_observations,
                                               equations, residual, stats, apply)


def anchors(job, plan, count):
    diagnostics=json.loads(plan.read_bytes())['diagnostics']
    usable=[r for r in diagnostics if r['status']=='measured planar support proxy'
            and r['distinct_heads']>=3]
    rng=np.random.default_rng(831)
    wide=rng.choice(len(usable),count//2,replace=False)
    wide_set=set(wide)
    rest=[i for i in range(len(usable)) if i not in wide_set]
    rest.sort(key=lambda i: usable[i]['cross_head_offset_m'] or 0,reverse=True)
    selected=[usable[i] for i in [*wide,*rest[:count-len(wide)]]]
    rows=np.asarray([r['row'] for r in selected],np.int64)
    xyz=compact.take_xyz(job,rows)
    if not np.array_equal(xyz,np.asarray([r['anchor'] for r in selected],np.float32)):
        raise ValueError('Anchor provenance mismatch')
    return rows,xyz


def constraints(center,points,heads,incomplete):
    """Hold the candidate head out of the patch fit, require two other heads."""
    if incomplete:
        return []
    p=points.astype(float)-center
    keep=np.linalg.norm(p,axis=1)<.018
    p,heads=p[keep],heads[keep]
    result=[]
    for sid in np.unique(heads):
        other=p[heads!=sid]
        labels=heads[heads!=sid]
        target=p[heads==sid]
        if len(target)<10 or len(other)<40:
            continue
        eig,axes=np.linalg.eigh(np.cov(other.T))
        if eig[1]<1e-5 or eig[0]>.015*eig[1]:
            continue
        normal=axes[:,0]
        # Compare projections within a common central tangent disk.
        other_r=np.linalg.norm(other@axes[:,1:],axis=1)
        target_r=np.linalg.norm(target@axes[:,1:],axis=1)
        other,labels=other[other_r<.012],labels[other_r<.012]
        target=target[target_r<.012]
        if len(target)<8 or len(other)<24:
            continue
        h=other@normal
        groups=[np.median(h[labels==i]) for i in np.unique(labels) if (labels==i).sum()>=8]
        if len(groups)<2 or np.ptp(groups)>.0015:
            continue
        plane=np.median(groups)
        if np.quantile(abs(h-plane),.9)>.002:
            continue
        z=target@normal
        candidate=target[np.argmin(abs(z-np.median(z)))]+center
        # Conservative patch-level uncertainty, independent of pixel count.
        sigma=max(.0008,np.quantile(abs(h-plane),.9)*.6)
        result.append((int(sid),candidate,normal,float(center@normal+plane),sigma))
    return result


def collect(job,centers,seq):
    observed=[]
    for i in range(0,len(centers),64):
        batch=centers[i:i+64]
        for j,(center,data) in enumerate(zip(batch,neighborhoods(job,batch,pass_id=seq),strict=True)):
            observed.extend((i+j,*r) for r in constraints(center,*data))
    return observed


def matrix(rows,center):
    p=np.array([r[2] for r in rows]); n=np.array([r[3] for r in rows])
    target=np.array([r[4] for r in rows]); sig=np.array([r[5] for r in rows])
    A=equations(p,n,center)
    b=np.einsum('ij,ij->i',p,n)-target
    return A,b,sig


def robust(A,b,sig):
    x=np.zeros(8)
    for _ in range(6):
        e=(b+A@x)/sig
        w=1/(sig*np.sqrt(np.hypot(1,e/2)))
        x,_,rank,s=np.linalg.lstsq(A*w[:,None],-b*w,rcond=None)
        if rank!=8:
            raise ValueError('Not observable')
    return x,float(s[0]/s[-1])


def run(job,plan,roots,count=256):
    rows,centers=anchors(job,plan,count)
    first=collect(job,centers,0)
    second=collect(job,centers,1)
    print('Independent local constraints',len(first),len(second),flush=True)
    fixed,coarse=datasets(job,roots)
    result=[]
    for sid in fixed[0]:
        training=[r for r in first if r[1]==sid and r[0]%4!=0]
        test=[r for r in second if r[1]==sid and r[0]%4==0]
        if len(training)<15 or len(test)<5:
            result.append(dict(id=sid,status='insufficient cross-head support',train=len(training),test=len(test)))
            continue
        base=common_model(*fixed[0][sid]); center=base[0]
        wall=[load_observations(*d[sid],base) for d in (*fixed,coarse)]
        train=wall[0]; keep=~train['held']
        Aw=equations(train['baseline'][keep],train['normal'][keep],center)
        bw=residual(train['baseline'],train)[keep]
        # Limit wall weighting to 1000 effective independent observations to avoid
        # treating adjacent angular cells as millions of independent pose priors.
        sw=train['sigma'][keep]*np.sqrt(max(1.,len(Aw)/1000))
        Ao,bo,so=matrix(training,center)
        x,condition=robust(np.vstack((Aw,Ao)),np.r_[bw,bo],np.r_[sw,so])
        At,bt,_=matrix(test,center)
        wall_diagnostics=[]
        for k,obs in enumerate(wall):
            mask=obs['held'] if k<2 else np.ones(len(obs['held']),bool)
            before=residual(obs['baseline'],obs)[mask]
            after=residual(apply(obs['baseline'],center,x),obs)[mask]
            wall_diagnostics.append(dict(before_mm=stats(before),after_mm=stats(after),count=int(mask.sum())))
        before=stats(bt); after=stats(bt+At@x)
        # Eligibility requires material improvement exceeding a 0.1 mm floor
        # in the independent spatial/pass test, no P90 degradation >0.05 mm on
        # any wall exposure, and at least 20 independent held-out patches.
        eligible=(len(test)>=20 and before[0]-after[0]>.1 and before[1]-after[1]>.1
                  and all(r['after_mm'][1]-r['before_mm'][1]<=.05 for r in wall_diagnostics))
        result.append(dict(id=sid,status='candidate' if eligible else 'retain existing calibration',
            train=len(training),test=len(test),condition=condition,correction=x.tolist(),
            training_before_mm=stats(bo),training_after_mm=stats(bo+Ao@x),
            holdout_before_mm=before,holdout_after_mm=after,wall=wall_diagnostics))
        print(sid,len(training),len(test),np.round(before,3),np.round(after,3),eligible,flush=True)
    return dict(anchor_rows=rows.tolist(),plan_sha256=digest(plan),pass0_constraints=len(first),
                pass1_constraints=len(second),stations=result)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('job','plan','output'):
        p.add_argument(name,type=Path)
    p.add_argument('roots',nargs='+',type=Path)
    p.add_argument('--anchors',type=int,choices=(256,1024),default=256)
    a=p.parse_args(); start=time.monotonic()
    result=run(a.job,a.plan,a.roots,a.anchors)
    result['wall_s']=time.monotonic()-start
    with a.output.open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2)
