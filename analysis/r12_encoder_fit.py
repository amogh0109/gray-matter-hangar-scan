"""Measured accepted-anchor wheel gain fit and chronological holdout diagnostic."""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from rebuild.r09_registration import OdometryPrior,rotation2
from rebuild.mobile_rig import CONFIG,wheel_rates,odometry


def angle(x):return np.arctan2(np.sin(x),np.cos(x))


def increments(poses):
    out=[]
    for a,b in zip(poses[:-1],poses[1:]):
        d=np.r_[rotation2(a[2]).T@(b[:2]-a[:2]),angle(b[2]-a[2])]
        out.append(d)
    return np.asarray(out)


def integrate(start,delta,gains):
    pose=np.array(start,float)
    for d in delta:
        local=odometry(wheel_rates(*d)*(1+gains))
        pose[:2]+=rotation2(pose[2])@local[:2];pose[2]=angle(pose[2]+local[2])
    return pose


def errors(intervals,gains):
    e=[]
    for start,delta,target in intervals:
        p=integrate(start,delta,gains);d=p-target;d[2]=angle(d[2]);e.append(d)
    return np.asarray(e)


def run(job,basefile,out):
    m=json.loads(basefile.read_bytes())['estimates'];t=np.array([r['t'] for r in m]);p=np.array([r['pose'] for r in m])
    delta=increments(p)
    frames=[]
    for f in sorted((job/'motion/mr130').glob('*.json')):
        r=json.loads(f.read_bytes())
        if r['accepted'] and int(f.stem)<=70:
            i=int(np.argmin(abs(t-r['t'])));assert abs(t[i]-r['t'])<1e-4
            frames.append((int(f.stem),i,np.array(r['updated_base_estimate'])))
    intervals=[(a[2],delta[a[1]:b[1]],b[2]) for a,b in zip(frames[:-1],frames[1:])]
    split=int(.8*len(intervals));train=intervals[:split];hold=intervals[split:]
    A=[];target=[]
    for start,steps,end in train:
        prior=OdometryPrior(start)
        for d in steps:prior.update(d)
        e=end-prior.pose;e[2]=angle(e[2]);A.append(prior.jacobian[:,3:]);target.append(e)
    A=np.vstack(A);target=np.concatenate(target);sigma=np.tile([.015,.015,.005],len(train))
    prior_sigma=CONFIG['test_only']['encoder_scale_sigma']
    fit=least_squares(lambda g:np.r_[(A@g-target)/sigma,g/prior_sigma],np.zeros(4),loss='soft_l1')
    gains=fit.x
    def stats(e):
        return dict(xy_mm=np.quantile(np.linalg.norm(e[:,:2],axis=1)*1000,[.5,.9]).tolist(),
                    yaw_mrad=np.quantile(abs(e[:,2])*1000,[.5,.9]).tolist())
    before=stats(errors(hold,np.zeros(4)));after=stats(errors(hold,gains))
    eligible=(max(abs(gains))<3*prior_sigma and after['xy_mm'][0]<.8*before['xy_mm'][0] and
              after['xy_mm'][1]<before['xy_mm'][1] and after['yaw_mrad'][1]<before['yaw_mrad'][1])
    result=dict(status='validated' if eligible else 'reject calibration',training=len(train),holdout=len(hold),
                parameters=gains.tolist(),prior_sigma=prior_sigma,held_before=before,held_after=after,
                training_before=stats(errors(train,np.zeros(4))),training_after=stats(errors(train,gains)),
                training_last_frame=frames[split][0],holdout_frames=[v[0] for v in frames[split+1:]],
                qualification='Accepted measured wrist base anchors, raw controller pose increments only; no simulator trace.')
    with out.open('x',encoding='utf8') as f:json.dump(result,f,indent=2)
    print(json.dumps(result),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    for k in ('job','basefile','out'):parser.add_argument(k,type=Path)
    a=parser.parse_args();run(a.job,a.basefile,a.out)
