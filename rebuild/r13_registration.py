"""Trust-region native wrist registration, isolated R13 engineering variant."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from .r12_registration import (coarse_fit,split,planar_delta,transform_difference,independent_support)
from .r08_registration import inside
from .r09_registration import align as original_align,apply,sequence_check


def align(source,reference,T,covariance,*,independent=False):
    """Select and refine pose solely from training, then use R12 holdout caps.

    Fixed-support training objective includes unmatched returns and tangential
    nearest distance. Backtracking prevents an ICP increment from improving a
    local plane residual by sliding out of independently sampled support.
    """
    C=np.asarray(covariance,float);np.linalg.cholesky(C)
    precision=np.zeros((6,6)) if independent else np.linalg.inv(C)
    info=dict(accepted=False,reason='insufficient measured overlap',training=0,holdout=0,
              prior_covariance=C.tolist(),method='R13 measured trust-region refinement')
    if len(source)<256:return T,info
    if len(source)>24000:source=source[np.linspace(0,len(source)-1,24000,dtype=int)]
    p=source@T[:3,:3].T;center=T[:3,3]
    gap=min(.18,max(.035,3*(np.sqrt(np.linalg.eigvalsh(C[:3,:3])[-1])+
                           2*np.sqrt(np.linalg.eigvalsh(C[3:,3:])[-1]))))
    dest=reference.patch(p+center,gap+.08)
    if len(dest)<100:return T,info
    tree=cKDTree(dest);neighbors=dest[tree.query(dest,k=12)[1]]
    d=neighbors-neighbors.mean(axis=1,keepdims=True)
    vals,axes=np.linalg.eigh(d.transpose(0,2,1)@d/12)
    valid=(vals[:,1]>1e-9)&(vals[:,0]<.22*vals[:,1])&(vals[:,2]<.0064)
    dest=dest[valid];normals=axes[valid,:,0]
    if len(dest)<100:return T,info
    tree=cKDTree(dest)
    reserved=(np.floor(source/.05).astype(np.int64)@np.array([19,31,7]))%5==0
    train=p[~reserved];test=p[reserved]
    info.update(training=len(train),holdout=len(test),fixed_patch=len(dest))
    if len(test)<48 or len(train)<160:return T,info
    adjust=np.eye(3);shift=np.zeros(3)

    def residual(v,R,t,radius):
        q=v@R.T;world=q+center+t
        distance,k=tree.query(world,distance_upper_bound=radius)
        keep=np.isfinite(distance);normal=normals[k[keep]]
        e=np.einsum('ij,ij->i',world[keep]-dest[k[keep]],normal)
        J=np.column_stack((normal,np.cross(q[keep],normal)))
        return e,J,keep,distance[keep]

    def merit(v,R,t):
        e,_,keep,dist=residual(v,R,t,gap)
        # Fixed evaluation radius and fixed denominator, independently of the
        # narrowing correspondence radius in the solver. Cap outlier influence
        # without making disappearance of observations advantageous.
        loss=np.full(len(v),.035)
        loss[keep]=np.minimum(.035,np.hypot(e,.25*dist))
        x=np.r_[t,Rotation.from_matrix(R).as_rotvec()]
        return float(loss.mean()+.0001*(x@precision@x)/16.812)

    before,_,hold,_=residual(test,adjust,shift,gap)
    if len(before)<48:return T,info
    initial_merit=merit(train,adjust,shift);cost=initial_merit;steps=[]
    for radius in np.linspace(gap,max(.028,min(.055,gap)),8):
        e,J,_,_=residual(train,adjust,shift,radius)
        if len(e)<120:return T,info
        scale=np.clip(np.median(abs(e))*1.48,.002,.02)
        weight=1/(1+(e/(2*scale))**2)*min(1,250/len(e))/scale**2
        H=J.T@(J*weight[:,None])+precision
        state=np.r_[shift,Rotation.from_matrix(adjust).as_rotvec()]
        if np.linalg.matrix_rank(H)<6:
            info['reason']='R13 measurement geometry unobservable';return T,info
        step=np.linalg.solve(H,-J.T@(weight*e)-precision@state)
        # All candidates use training only, with an invariant cost. No test
        # sample is read to rank a step or choose a recovery hypothesis.
        accepted_step=False
        for fraction in (1.,.5,.25,.125,.0625):
            R=Rotation.from_rotvec(fraction*step[3:]).as_matrix()@adjust
            t=shift+fraction*step[:3];value=merit(train,R,t)
            if value<cost-1e-8:
                adjust,shift,cost=R,t,value;steps.append(fraction);accepted_step=True;break
        if not accepted_step:steps.append(0.)
    # Covariance must come from actual final support, not the last attempted
    # update. The original angular/translation/innovation and holdout gates remain.
    e,J,_,_=residual(train,adjust,shift,max(.028,min(.055,gap)))
    if len(e)<120:return T,info
    scale=np.clip(np.median(abs(e))*1.48,.002,.02)
    weight=1/(1+(e/(2*scale))**2)*min(1,250/len(e))/scale**2
    information=J.T@(J*weight[:,None])
    if np.linalg.matrix_rank(information+precision)<6:
        info['reason']='R13 measurement geometry unobservable';return T,info
    posterior=np.linalg.inv(information+precision)
    after,_,still,_=residual(test[hold],adjust,shift,gap)
    loss=np.full(len(before),gap);loss[still]=abs(after)
    post=np.sqrt(np.diag(posterior));state=np.r_[shift,Rotation.from_matrix(adjust).as_rotvec()]
    innovation_cov=C+posterior if independent else C
    nis=float(state@np.linalg.solve(innovation_cov,state));median=float(np.median(loss));initial=float(np.median(abs(before)));p90=float(np.percentile(loss,90))
    info.update(holdout_overlap=len(before)/len(test),held_before_mm=initial*1000,held_after_mm=median*1000,
        held_p90_mm=p90*1000,held_before_p90_mm=float(np.percentile(abs(before),90)*1000),
        translation_m=float(np.linalg.norm(shift)),rotation_rad=float(np.linalg.norm(state[3:])),correction=state.tolist(),
        innovation_squared=nis,posterior_std=post.tolist(),posterior_covariance=posterior.tolist(),
        normal_rank=int(np.linalg.matrix_rank(J,tol=.01)),geometry_eigenvalues=np.linalg.eigvalsh(information).tolist(),
        training_merit_before_m=initial_merit,training_merit_after_m=cost,training_steps=steps,
        independent_measurement_fit=bool(independent))
    if np.linalg.norm(shift)>.18 or np.linalg.norm(state[3:])>.09 or nis>16.812:
        info['reason']='correction exceeds motion prior'
    elif len(before)<.12*len(test) or np.mean(still)<.8:
        info['reason']='insufficient independent overlap'
    elif median>.006 or median>initial+.00025 or p90>.02:
        info['reason']='held-out measurement disagreement'
    elif max(post[:3])>.012 or max(post[3:])>.009:
        info['reason']='poorly constrained residual pose'
    else:
        final=T.copy();final[:3,:3]=adjust@T[:3,:3];final[:3,3]+=shift
        info.update(accepted=True,reason='validated measured overlap');return final,info
    return T,info


def independent_map_registration(source,reference,prediction,tracking_covariance,raw,raw_covariance,eyes,margin,previous=None):
    """Independent full-rank measured pose likelihood versus two pose priors.

    Raw and predicted poses are not averaged together. A train-only fit without
    either prior supplies geometry covariance. The innovation covariance is
    the sum of the relevant prior and independent measurement covariance. The
    same six-dimensional 99% chi-square limit and actual holdout caps apply.
    """
    source=source[inside(apply(source,prediction),eyes,margin)]
    T,gate=align(source,reference,prediction,tracking_covariance,independent=True)
    gate.update(method='R13 independent measured map likelihood',prediction=prediction.tolist())
    if not gate['accepted']:return prediction,gate
    P=np.asarray(gate['posterior_covariance'],float)
    d=transform_difference(T,raw)
    nis=float(d@np.linalg.solve(raw_covariance+P,d))
    check=sequence_check(source,T,previous)
    gate.update(raw_map_innovation_squared=nis,raw_map_innovation_covariance=(raw_covariance+P).tolist(),
                sequence_check=check)
    if nis>16.812 or check['status']=='disagreement':
        gate.update(accepted=False,reason='R13 independent map innovation or sequence failed');return prediction,gate
    return T,gate


def covariance_seeds(raw,prediction,C,range_m):
    """Deterministic measured-uncertainty axes, including position/yaw coupling."""
    planar=C[np.ix_([0,1,5],[0,1,5])]
    metric=np.diag([1.,1.,range_m]);eig,axes=np.linalg.eigh(metric@planar@metric)
    offsets=[]
    for value,axis in zip(eig,axes.T):
        for multiple in (-2.,-1.,1.,2.):
            d=np.linalg.solve(metric,axis*np.sqrt(max(0.,value))*multiple)
            if .035<np.linalg.norm(metric@d) and np.linalg.norm(d[:2])<=1.5 and abs(d[2])<=.25:
                offsets.append(d)
    return [prediction,raw,*[planar_delta(raw,d) for d in offsets]]


def relocalize_covariant(source,reference,prediction,raw,C,eyes,margin,keyframes=()):
    """Map hypotheses based on full measured covariance, unchanged final gates."""
    C=np.asarray(C,float);np.linalg.cholesky(C);precision=np.linalg.inv(C)
    gate=dict(accepted=False,reason='R13 no identifiable measured recovery',method='R13 covariance-guided map hypotheses')
    if len(source)<256:return prediction,gate
    radius=min(1.5,max(.15,3*np.sqrt(np.linalg.eigvalsh(C[:2,:2])[-1])))
    train=source[~split(source)]
    if len(train)>1800:train=train[np.linspace(0,len(train)-1,1800,dtype=int)]
    seeds=covariance_seeds(raw,prediction,C,float(np.clip(np.median(np.linalg.norm(train,axis=1)),.8,2.7)))
    # Preserve the calibrated previous local search as additional hypotheses.
    for q in ((.4,0,0),(-.4,0,0),(0,.4,0),(0,-.4,0),(0,0,.07),(0,0,-.07)):
        if np.linalg.norm(q[:2])<=radius:seeds.append(planar_delta(prediction,np.array(q)))
    candidates=[]
    for seed in seeds:
        candidate=coarse_fit(train,reference,seed,eyes,margin,radius)
        if candidate is None:continue
        d=transform_difference(candidate['T'],raw);nis=float(d@precision@d)
        if nis<=16.812:candidates.append((candidate,nis))
    gate.update(training_hypotheses=len(candidates),seeds=len(seeds))
    if not candidates:return prediction,gate
    candidates.sort(key=lambda c:c[0]['merit']);fit,nis=candidates[0];seed=fit['T']
    similar=[(q,n) for q,n in candidates if q['merit']<=fit['merit']*1.10]
    def distinct(Ta,Tb):
        d=transform_difference(Ta,Tb);return np.linalg.norm(d[:3])>.04 or np.linalg.norm(d[3:])>.025
    selected_key=None
    if any(distinct(q['T'],seed) for q,_ in similar[1:]):
        options=[]
        for q,n in similar:
            witness=independent_support(train,q['T'],keyframes) if keyframes else None
            if witness is not None:options.append((witness,q,n))
        options.sort(key=lambda x:x[0][0])
        if options:
            witness,q,n=options[0]
            other=[w for w,r,_ in options[1:] if distinct(r['T'],q['T'])]
            if not other or other[0][0]>witness[0]*1.10:
                fit,nis,seed,selected_key=q,n,q['T'],witness[1]
        if selected_key is None:
            gate['reason']='R13 ambiguous measured map hypotheses';return prediction,gate
    source=source[inside(apply(source,seed),eyes,margin)]
    T,gate=original_align(source,reference,seed,C)
    gate.update(method='R13 covariance-guided map hypotheses',seeds=len(seeds),coarse_hypotheses=len(candidates),
                coarse_pose=seed.tolist(),coarse_raw_nis=nis,coarse_train={k:v for k,v in fit.items() if k!='T'})
    if not gate['accepted']:return prediction,gate
    if selected_key is not None:
        check=sequence_check(source,T,keyframes[selected_key]);gate['independent_keyframe_check']=check
        if check['status']!='consistent':
            gate.update(accepted=False,reason='R13 independent keyframe disagreement');return prediction,gate
    d=transform_difference(T,raw);nis=float(d@precision@d);gate['raw_map_innovation_squared']=nis
    if nis>16.812:
        gate.update(accepted=False,reason='R13 raw map innovation failed');return prediction,gate
    return T,gate
