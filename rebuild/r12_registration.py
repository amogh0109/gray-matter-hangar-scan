"""Measured-map wrist reacquisition after encoder drift; isolated R12 experiment."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from .r08_registration import inside
from .r09_registration import align,apply,rotation2,planar_matrix,sequence_check


def split(source):
    return (np.floor(source/.05).astype(np.int64) @ np.array([19,31,7]))%5==0


def planar_delta(T,shift):
    out=T.copy()
    out[:3,:3]=Rotation.from_rotvec([0.,0.,shift[2]]).as_matrix()@T[:3,:3]
    out[:2,3]+=shift[:2]
    return out


def transform_difference(a,b):
    return np.r_[a[:3,3]-b[:3,3],Rotation.from_matrix(a[:3,:3]@b[:3,:3].T).as_rotvec()]


def patch_normals(ref,world,radius):
    p=ref.patch(world,radius)
    if len(p)<100:
        return None
    tree=cKDTree(p);neighbors=p[tree.query(p,k=12)[1]]
    d=neighbors-neighbors.mean(1,keepdims=True)
    e,v=np.linalg.eigh(d.transpose(0,2,1)@d/12)
    good=(e[:,1]>1e-9)&(e[:,0]<.22*e[:,1])&(e[:,2]<.0064)
    p=p[good];n=v[good,:,0]
    return (cKDTree(p),p,n) if len(p)>=100 else None


def coarse_fit(source,ref,seed,eyes,margin,radius):
    """Train-only planar correction, with changing foreground/measurement matches."""
    provisional=apply(source,seed)
    target=patch_normals(ref,provisional,radius+.12)
    if target is None:
        return None
    tree,dest,normals=target
    x=np.zeros(3)
    for threshold in (min(radius,.70),.35,.20,.12,.075,.045,.035):
        for _ in range(3):
            T=planar_delta(seed,x);world=apply(source,T)
            distance,idx=tree.query(world,distance_upper_bound=threshold)
            ok=np.isfinite(distance)&inside(world,eyes,margin)
            if ok.sum()<max(120,.12*len(source)):
                return None
            p=world[ok];n=normals[idx[ok]];delta=p-dest[idx[ok]]
            e=np.einsum('ij,ij->i',delta,n)
            J=np.column_stack((n[:,:2],np.cross(p-T[:3,3],n)[:,2]))
            scale=np.clip(1.4826*np.median(abs(e)),.002,.04)
            weight=1/(1+(e/(2*scale))**2)
            info=J.T@(J*weight[:,None])
            if np.linalg.matrix_rank(info)<3:
                return None
            step=np.linalg.solve(info,-J.T@(weight*e))
            x+=np.clip(step,[-.25,-.25,-.06],[.25,.25,.06])
            if np.linalg.norm(x[:2])>radius or abs(x[2])>.25:
                return None
    T=planar_delta(seed,x);world=apply(source,T)
    dist,idx=tree.query(world,distance_upper_bound=.035)
    ok=np.isfinite(dist)&inside(world,eyes,margin)
    if ok.sum()<max(160,.20*len(source)):
        return None
    p=world[ok];n=normals[idx[ok]];e=np.einsum('ij,ij->i',p-dest[idx[ok]],n)
    J=np.column_stack((n[:,:2],np.cross(p-T[:3,3],n)[:,2]))
    sigma=max(.002,1.4826*np.median(abs(e)))
    I=J.T@J*min(1.,250/len(J))/sigma**2
    if np.linalg.matrix_rank(I)<3:
        return None
    std=np.sqrt(np.diag(np.linalg.inv(I)))
    # Prevent plane-only/repetitive geometry acting as an absolute map anchor.
    if max(std[:2])>.02 or std[2]>.015:
        return None
    loss=np.full(len(source),.035);loss[ok]=np.minimum(.035,abs(e)+.25*dist[ok])
    return dict(T=T,merit=float(np.mean(loss)),overlap=float(ok.mean()),planar_std=std.tolist(),
                training_p90_mm=float(np.quantile(abs(e),.9)*1000))


def independent_support(points,T,keyframes):
    """Training-only agreement with separate, previously accepted wrist pixels."""
    world=apply(points,T);best=None
    for i,(tree,normals,xyz) in enumerate(keyframes):
        d,k=tree.query(world,distance_upper_bound=.035)
        mask=np.isfinite(d)
        if mask.sum()<max(120,.20*len(points)):
            continue
        p=world[mask];n=normals[k[mask]]
        e=np.abs(np.einsum('ij,ij->i',p-xyz[k[mask]],n))
        if np.median(e)>.006 or np.quantile(e,.90)>.020:
            continue
        J=np.column_stack((n[:,:2],np.cross(p-T[:3,3],n)[:,2]))
        I=J.T@J*min(1,250/len(J))/max(.002,1.4826*np.median(e))**2
        if np.linalg.matrix_rank(I)<3:
            continue
        std=np.sqrt(np.diag(np.linalg.inv(I)))
        if max(std[:2])>.025 or std[2]>.02:
            continue
        loss=np.full(len(points),.035);loss[mask]=np.minimum(.035,e+.25*d[mask])
        merit=float(loss.mean())
        if best is None or merit<best[0]:
            best=(merit,i,float(mask.mean()))
    return best


def relocalize(source,reference,prediction,raw_prior,raw_covariance,eyes,margin,keyframes=()):
    """Freeze a train-only map hypothesis, validate using the unchanged local gates.

    Covariance is measured encoder uncertainty before the correction. The raw
    pose's accumulated drift is not a physical per-exposure motion. Require a
    separately observed, bounded, identifiable map correction, or fail closed.
    """
    source=np.asarray(source,float);C=np.asarray(raw_covariance,float)
    reject=dict(accepted=False,reason='R12 no identifiable measured recovery',method='R12 planar map reacquisition')
    if len(source)<256 or C.shape!=(6,6) or not np.isfinite(C).all():
        return prediction,reject
    C=(C+C.T)*.5;np.linalg.cholesky(C)
    sigma=float(np.sqrt(np.linalg.eigvalsh(C[:2,:2])[-1]))
    radius=min(1.5,max(.15,3*sigma))
    train=source[~split(source)]
    if len(train)>1800:
        train=train[np.linspace(0,len(train)-1,1800,dtype=int)]
    # Independent bounded seeds; none generated from the object or evaluator.
    offsets=[(0.,0.,0.),(+.40,0.,0.),(-.40,0.,0.),(0.,+.40,0.),(0.,-.40,0.),(0.,0.,+.07),(0.,0.,-.07)]
    seeds=[prediction,raw_prior]
    seeds.extend(planar_delta(prediction,np.array(q)) for q in offsets[1:] if np.linalg.norm(q[:2])<=radius)
    precision=np.linalg.inv(C);candidates=[]
    for seed in seeds:
        fit=coarse_fit(train,reference,seed,eyes,margin,radius)
        if fit is None:
            continue
        innovation=transform_difference(fit['T'],raw_prior)
        nis=float(innovation@precision@innovation)
        if nis<=16.812:
            candidates.append((fit,nis))
    reject['training_hypotheses']=len(candidates)
    if not candidates:
        return prediction,reject
    candidates.sort(key=lambda value:value[0]['merit'])
    fit,nis=candidates[0];seed=fit['T']
    # The holdout is not used to select or retry hypotheses. Reject distinct
    # similarly supported modes rather than assert an arbitrary pose.
    ambiguous=[]
    for alternative,_ in candidates[1:]:
        distance=transform_difference(alternative['T'],seed)
        if (np.linalg.norm(distance[:3])>.04 or np.linalg.norm(distance[3:])>.025) and alternative['merit']<fit['merit']*1.10:
            ambiguous.append(alternative)
    selected_keyframe=None
    if ambiguous:
        if keyframes:
            options=[]
            for candidate,raw_nis in candidates:
                if candidate['merit']>fit['merit']*1.10:
                    continue
                witness=independent_support(train,candidate['T'],keyframes)
                if witness is not None:
                    options.append((witness,candidate,raw_nis))
            options.sort(key=lambda x:x[0][0])
            if options:
                witness,chosen,chosen_nis=options[0]
                distinct=[w for w,c,_ in options[1:] if np.linalg.norm(transform_difference(c['T'],chosen['T'])[:3])>.04 or
                          np.linalg.norm(transform_difference(c['T'],chosen['T'])[3:])>.025]
                if not distinct or distinct[0][0]>witness[0]*1.10:
                    fit,nis=chosen,chosen_nis;seed=fit['T'];selected_keyframe=witness[1]
        if selected_keyframe is None:
            reject['reason']='R12 ambiguous measured map hypotheses'
            reject['ambiguous_hypotheses']=[dict(merit=v['merit'],overlap=v['overlap'],pose=v['T'].tolist()) for v in [fit,*ambiguous]]
            return prediction,reject
    filtered=source[inside(apply(source,seed),eyes,margin)]
    final,gate=align(filtered,reference,seed,C)
    gate.update(method='R12 planar map reacquisition',coarse_hypotheses=len(candidates),
                coarse_train={k:v for k,v in fit.items() if k!='T'},coarse_raw_nis=nis,
                coarse_pose=seed.tolist(),prediction=prediction.tolist())
    if not gate['accepted']:
        return prediction,gate
    if selected_keyframe is not None:
        check=sequence_check(filtered,final,keyframes[selected_keyframe]);gate['independent_keyframe_check']=check
        if check['status']!='consistent':
            gate.update(accepted=False,reason='R12 independent keyframe holdout unavailable or inconsistent')
            return prediction,gate
    innovation=transform_difference(final,raw_prior)
    nis=float(innovation@precision@innovation)
    gate.update(raw_map_innovation_squared=nis,raw_map_translation_m=float(np.linalg.norm(innovation[:3])),
                raw_map_rotation_rad=float(np.linalg.norm(innovation[3:])))
    if nis>16.812:
        gate.update(accepted=False,reason='R12 independent map update outside measured odometry uncertainty')
        return prediction,gate
    return final,gate


def corrected_base(base,raw_camera,registered_camera):
    """Convert a verified camera planar map correction to the controller frame."""
    R=registered_camera[:3,:3]@raw_camera[:3,:3].T
    yaw=np.arctan2(R[1,0],R[0,0]);lever=raw_camera[:2,3]-np.asarray(base)[:2]
    xy=registered_camera[:2,3]-rotation2(yaw)@lever
    return np.r_[xy,np.arctan2(np.sin(base[2]+yaw),np.cos(base[2]+yaw))]


def map_update(raw_base,raw_camera,registered_camera,gate):
    """One accepted observation yields one absolute SE(2) update and covariance."""
    if not gate.get('accepted') or 'posterior_covariance' not in gate:
        raise ValueError('No validated independent map update')
    base=corrected_base(np.asarray(raw_base),raw_camera,registered_camera)
    lever=registered_camera[:2,3]-base[:2]
    J=np.eye(3);J[:2,2]=[lever[1],-lever[0]]
    P=np.asarray(gate['posterior_covariance'],float)
    P=J@P[np.ix_([0,1,5],[0,1,5])]@J.T
    P=(P+P.T)*.5;np.linalg.cholesky(P)
    # Retain conservative independent hand-eye/encoder floors already present
    # in the registration posterior; do not replace it by a second information fit.
    gate.update(updated_base_estimate=base.tolist(),updated_base_covariance=P.tolist(),
                update_contract='absolute map-frame SE(2) state; consume once')
    return base,P


def register_with_external_anchor(source,reference,raw_camera,raw_base,anchor_base,
                                  anchor_covariance,optical_covariance,eyes,margin,previous=None):
    """Independent lidar/fiducial map anchor followed by measured wrist validation.

    Caller must supply an independently validated external base observation and
    full covariance. A predicted/stale or wrist-derived anchor is ineligible.
    The wrist gate cannot turn a failed external localization into a pose.
    """
    raw_base=np.asarray(raw_base,float);anchor_base=np.asarray(anchor_base,float)
    B=np.asarray(anchor_covariance,float);M=np.asarray(optical_covariance,float)
    if B.shape!=(3,3) or M.shape!=(6,6) or not np.isfinite(B).all() or not np.isfinite(M).all():
        raise ValueError('Independent anchor covariance required')
    np.linalg.cholesky(B);np.linalg.cholesky(M)
    T=planar_matrix(anchor_base)@np.linalg.inv(planar_matrix(raw_base))@raw_camera
    lever=T[:2,3]-anchor_base[:2]
    J=np.zeros((6,3));J[0,0]=J[1,1]=J[5,2]=1.;J[:2,2]=[-lever[1],lever[0]]
    C=J@B@J.T+M
    source=source[inside(apply(source,T),eyes,margin)]
    final,gate=align(source,reference,T,C)
    gate.update(method='R12 independently anchored wrist registration',prediction=T.tolist(),
                external_anchor_covariance=B.tolist())
    if gate['accepted']:
        check=sequence_check(source,final,previous);gate['sequence_check']=check
        if check['status']=='disagreement':
            gate.update(accepted=False,reason='R12 independent prior-frame disagreement')
            return raw_camera,gate
        map_update(raw_base,raw_camera,final,gate)
    return final if gate['accepted'] else raw_camera,gate
