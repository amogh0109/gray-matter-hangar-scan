"""Offline proposed SE(2) continuity gate. Reads estimated poses only, no scene."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import diags,eye,vstack
from scipy.spatial import cKDTree


def motion(odom,t):
    # Same scales as the window ICP wheel factors. Assume independent increments.
    d=np.diff(odom,axis=0)
    dist=np.linalg.norm(d[:,:2],axis=1)
    dt=np.sqrt(np.clip(np.diff(t),.1,30.))
    xy=.0035*dt+.008*dist
    yaw=.002*dt+.003*dist
    scales=np.column_stack((xy,xy,yaw))
    def factors(x):
        heading=x[:-1,2]
        c,s=np.cos(heading),np.sin(heading)
        rotated=np.column_stack((c*d[:,0]-s*d[:,1],s*d[:,0]+c*d[:,1],d[:,2]))
        return np.diff(odom+x,axis=0)-rotated
    return factors,scales


def smooth(odom,t,observed,accepted):
    """Encoder-connected robust least squares. Uncorrected poses retain weak priors."""
    n=len(t)
    if not accepted.any():
        return np.zeros_like(odom)
    factors,sigma=motion(odom,t)
    # Measured anchors with a soft-L1 cost. Link and global priors stay quadratic.
    # The 30 mm / 15 mrad anchor scales are engineering assumptions.
    def residual(x):
        x=x.reshape(n,3)
        r=(x-observed)/[.030,.030,.015]
        r[~accepted]=0.
        robust=r*np.sqrt(2/(np.sqrt(1+r*r)+1))
        return np.concatenate(((x/[.16,.16,.025]).ravel(),robust.ravel(),
                               (factors(x)/sigma).ravel()))
    links=diags([1,1,1,1],[0,1,2,3],shape=(3*n-3,3*n),dtype=float)
    pattern=vstack([eye(3*n),eye(3*n),links],format='csr')
    result=least_squares(residual,np.zeros(3*n),jac_sparsity=pattern,x_scale='jac',max_nfev=60)
    if not result.success or not np.isfinite(result.x).all():
        raise ValueError('Continuity solver did not converge')
    return result.x.reshape(n,3)


def audit(frames):
    t=np.array([f['t'] for f in frames])
    odom=np.array([f['odometry'] for f in frames],float)
    anchors=np.array([f['registration']['method']!='odometry' for f in frames])
    correction=np.array([f['estimate'] for f in frames])-odom
    if len(t)<3 or np.any(np.diff(t)<=0) or not anchors.any():
        raise ValueError('Insufficient timed pose anchors')
    factors,sigma=motion(odom,t)
    def stats(x):
        r=factors(x)
        translation=np.linalg.norm(r[:,:2],axis=1)
        bad=translation>3*sigma[:,0]
        return dict(over_3sigma_xy=int(bad.sum()),over_3sigma_yaw=int((abs(r[:,2])>3*sigma[:,2]).sum()),
                    across_method_switches=int((bad&(anchors[:-1]!=anchors[1:])).sum()),
                    max_xy_m=float(translation.max()),max_yaw_rad=float(abs(r[:,2]).max()),
                    max_correction_m=float(np.linalg.norm(x[:,:2],axis=1).max()),
                    max_correction_rad=float(abs(x[:,2]).max()))
    candidate=smooth(odom,t,correction,anchors)
    # Leave every fourth accepted anchor out, rotate folds. These are noisy
    # estimates from overlapping windows, not independent pose ground truth.
    ids=np.flatnonzero(anchors)
    prediction=np.zeros_like(odom)
    for k in range(4):
        held=ids[k::4]
        used=anchors.copy()
        used[held]=False
        prediction[held]=smooth(odom,t,correction,used)[held]
    def discrepancy(x):
        err=(x-correction)[ids]
        return dict(mean_xy_m=float(np.mean(np.linalg.norm(err[:,:2],axis=1))),
                    mean_yaw_rad=float(np.mean(abs(err[:,2]))))
    before,after=stats(correction),stats(candidate)
    bounded=(after['max_correction_m']<.25 and after['max_correction_rad']<.055 and
             after['over_3sigma_xy']==after['over_3sigma_yaw']==0)
    return dict(frames=len(t),links=len(t)-1,anchors=len(ids),before=before,proposed=after,
                held_anchor_prior=discrepancy(np.zeros_like(odom)),
                held_anchor_prediction=discrepancy(prediction),passes_motion_gate=bounded,
                proposed_estimates=(odom+candidate).tolist(),
                state='Offline diagnostic only. Requires independent geometric validation. No cloud changed.')


def unused_depth(root,data,poses):
    """Paired adjacent-frame diagnostic on native pixels absent from all pose fits."""
    from .mobile_scan_registration import deproject,world
    from .mobile_scan import digest
    archive=root/'mobile_evidence.npz'
    if digest(archive)!=data['sha256'][archive.name]:
        raise ValueError('Changed foreground archive')
    with np.load(archive,allow_pickle=False) as evidence:
        training=evidence['raw_pixel']
    previous=None
    totals=np.zeros(3)
    n=pairs=observations=0
    for f,proposed in zip(data['frames'],poses,strict=True):
        path=root/f['depth_file']
        if digest(path)!=f['depth_sha256']:
            raise ValueError('Changed native exposure')
        z=np.load(path,allow_pickle=False).ravel()
        valid=z>0
        start=f['raw_start']
        valid[training[start:start+f['raw_count']]]=False
        pixel=np.flatnonzero(valid)
        local=deproject(pixel,z[pixel])
        local=local[local[:,2]>.10]
        local=local[::max(1,int(np.ceil(len(local)/8000)))]
        observations+=len(local)
        now=[world(local,q) for q in (f['odometry'],f['estimate'],proposed)]
        if previous is not None and len(local) and len(previous[0]):
            for j,(a,b) in enumerate(zip(previous,now)):
                for p,q in ((a,b),(b,a)):
                    d=cKDTree(p).query(q,distance_upper_bound=.09)[0]
                    totals[j]+=np.minimum(d,.09).sum()
            pairs+=1
            n+=len(previous[0])+len(local)
        previous=now
    if not n:
        raise ValueError('No withheld observations for sequence check')
    return dict(pairs=pairs,observations=observations,comparisons=n,
                mean_mm=dict(zip(('odometry','registered','proposed'),(1000*totals/n).tolist())),
                method='Bidirectional adjacent-frame nearest return, cap 90 mm including missing. '
                       'Native pixels absent from raw foreground, height over 100 mm, up to 8000 per frame. '
                       'Visibility, depth noise, and overlapping views affect this consistency check.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--unused-depth',action='store_true')
    args=parser.parse_args()
    raw=(args.source/'fusion.json').read_bytes()
    result=audit(json.loads(raw)['frames'])
    if args.unused_depth:
        result['unused_depth']=unused_depth(args.source,json.loads(raw),result['proposed_estimates'])
    result.update(run=args.source.name,source_sha256=hashlib.sha256(raw).hexdigest())
    with args.output.open('x',encoding='utf8') as fp:
        json.dump(result,fp,indent=2,allow_nan=False)
    print(json.dumps({k:v for k,v in result.items() if k!='proposed_estimates'},indent=2))
