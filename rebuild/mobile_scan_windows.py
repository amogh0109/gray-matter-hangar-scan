"""Windowed encoder and measured-cloud registration. No scene or external map."""
import numpy as np
from scipy.spatial import cKDTree
from .mobile_scan_refine import solve, Overlap
from .mobile_scan_registration import world


class Planes:
    """Compact measured surface search index used only for pose estimation."""
    def __init__(self,op):
        self.fixed=op.fixed
        self.test=op.test
        self.dense=op.dense
        # Estimate stable tangents once, not at the moving edge of each query.
        centers=op.local[np.linspace(0,len(op.local)-1,min(1024,len(op.local)),dtype=int)]
        k=min(len(op.local),125 if self.dense else 14)
        d,j=op.tree.query(centers,k=k)
        p=op.local[j]
        center=p.mean(1)
        x=p-center[:,None,:]
        eig,vec=np.linalg.eigh(x.transpose(0,2,1)@x)
        ratio=eig[:,0]/np.maximum(eig[:,1],1.e-9)
        valid=(d[:,-1]<.24)&(eig[:,1]>1.e-5)&(ratio<.55)
        self.centers=center[valid]
        self.normal=vec[valid,:,0]
        self.conf=np.clip(1.-ratio[valid]/.60,.12,1.)
        self.tree=cKDTree(self.centers)

    def match(self,q,level):
        target=Overlap.to_local(self.fixed,q)
        d,j=self.tree.query(target)
        normal=self.normal[j]
        err=np.sum((target-self.centers[j])*normal,axis=1)
        arm=world(target,(0.,0.,q[2]))
        n=world(normal,(0.,0.,q[2]))
        a=np.column_stack((n[:,:2],arm[:,0]*n[:,1]-arm[:,1]*n[:,0]))
        return a,err,d<(.22,.14,.09)[level],self.conf[j]


def window_fit(frames,indices,q,ts,overlap,local):
    """Overlapping short solves followed by independent held-out pose decisions."""
    planes=[]
    overlaps=[]
    for i in indices:
        op=overlap(i)
        p=Planes(op) if op is not None else None
        # The expensive native depth search tree is local to a single frame.
        # Only measured candidate anchors and tangent indexes span the solve.
        if op is not None:
            op.local=op.tree=None
        overlaps.append(op)
        planes.append(p if p is not None and len(p.centers)>=8 else None)
    n=len(q)
    votes=[[] for _ in q]
    width=min(n,9)
    starts=sorted(set(range(0,n-width+1,4))|{n-width})
    for start in starts:
        sl=slice(start,start+width)
        fit,info=solve(q[sl],ts[sl],planes[sl])
        for j,(pose,record) in enumerate(zip(fit,info)):
            i=start+j
            if not np.isfinite(pose).all():
                continue
            if (record.get('anchors',0)>=8 and record.get('rank',0)>=2 and
                    np.linalg.norm(pose[:2]-q[i,:2])<.25 and abs(pose[2]-q[i,2])<.055):
                votes[i].append((pose,record))
    before,after=[],[]
    accepted=0
    reasons={}
    for j,(i,options,op) in enumerate(zip(indices,votes,overlaps)):
        f=frames[i]
        f['estimate']=q[j].tolist()
        report=dict(method='odometry',windows=len(options),anchors=0)
        f['registration']=report
        reason='insufficient overlap'
        if op is not None:
            op.local=local(i)
            op.tree=cKDTree(op.local)
            prior=op.audit(q[j])
            actual=prior
            reason='unobservable or outside pose bounds'
            if options:
                poses=np.array([x[0] for x in options])
                pose=np.median(poses,axis=0)
                spread=np.max(np.linalg.norm(poses[:,:2]-pose[:2],axis=1))
                spread_yaw=np.max(np.abs(poses[:,2]-pose[2]))
                proposed=op.audit(pose)
                report.update(held_out=len(prior),spread_m=float(spread),
                              spread_rad=float(spread_yaw),
                              anchors=min(x[1]['anchors'] for x in options),
                              rank=min(x[1]['rank'] for x in options))
                if len(prior)>=10:
                    report.update(before_m=float(prior.mean()),candidate_m=float(proposed.mean()))
                reason='window disagreement'
                if spread<.05 and spread_yaw<.015:
                    reason='held-out improvement insufficient'
                    if (len(prior)>=10 and np.count_nonzero(proposed<.09)>=10 and
                            proposed.mean()<.98*prior.mean()):
                        accepted+=1
                        f['estimate']=pose.tolist()
                        report['method']='windowed planar ICP'
                        actual=proposed
                        reason='validated'
            before.extend(prior)
            after.extend(actual)
            op.local=op.tree=None
        report['decision']=reason
        reasons[reason]=reasons.get(reason,0)+1
    return dict(accepted=bool(accepted),accepted_frames=accepted,odometry_frames=n-accepted,
                method='windowed measured planes + wheel prior',window_size=width,
                windows=len(starts),decisions=reasons,bounded=True,held_out=len(before),
                before_m=float(np.mean(before)) if before else None,
                after_m=float(np.mean(after)) if after else None)
