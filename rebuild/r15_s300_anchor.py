"""Independent S300-to-measured-map stationary pose likelihood (research)."""
import numpy as np
from scipy.spatial import cKDTree
from .mobile_rig import CONFIG
from .r09_registration import rotation2


def estimate(points,reference,prediction):
    """S300 local measured XYZ, estimated base, measured fixed index only.

    Fit planar geometry using alternating train/held-out angular samples. This
    produces an engineering candidate, not a validated physical safety anchor.
    No wheel prior penalty is used in fitting; prediction bounds the search.
    """
    p=np.asarray(points,float);prior=np.asarray(prediction,float)
    reject=dict(accepted=False,reason='insufficient measured S300 map geometry')
    if p.ndim!=2 or p.shape[1]!=3 or len(p)<80:return prior,None,reject
    R=rotation2(prior[2]);world=np.column_stack((p[:,:2]@R.T+prior[:2],p[:,2]))
    dst=reference.patch(world,.3);dst=dst[abs(dst[:,2]-np.median(p[:,2]))<.035]
    if len(dst)<80:return prior,None,reject
    # Near-planar cross-section; reject broad/curved local normals.
    pts=dst[:,:2];tree=cKDTree(pts);K=10;near=pts[tree.query(pts,k=K)[1]]
    x=near-near.mean(1,keepdims=True);e,v=np.linalg.eigh(x.transpose(0,2,1)@x/K)
    ok=(e[:,1]>1e-7)&(e[:,0]<.15*e[:,1])&(e[:,1]<.04)
    pts=pts[ok];normals=v[ok,:,0]
    if len(pts)<80:return prior,None,reject
    tree=cKDTree(pts);hold=np.arange(len(p))%4==0
    sigma=float(CONFIG['sensors'][1]['sigma_floor_m'])
    def residual(src,pose,gate):
        rotated=src[:,:2]@rotation2(pose[2]).T;world=rotated+pose[:2]
        dist,idx=tree.query(world,distance_upper_bound=gate);good=np.isfinite(dist)
        n=normals[idx[good]];d=world[good]-pts[idx[good]];a=rotated[good]
        J=np.column_stack((n,-a[:,1]*n[:,0]+a[:,0]*n[:,1]))
        return np.einsum('ij,ij->i',d,n),J,good
    pose=prior.copy()
    for gate in (.20,.15,.12,.09,.09,.09):
        r,J,k=residual(p[~hold],pose,gate)
        if len(r)<40:return prior,None,reject
        w=1/(1+(r/(2*sigma))**2);I=J.T@(J*w[:,None])
        if np.linalg.matrix_rank(I)<3:return prior,None,reject
        step=np.linalg.solve(I,-J.T@(r*w));pose+=np.clip(step,[-.05,-.05,-.02],[.05,.05,.02])
        if np.linalg.norm(pose[:2]-prior[:2])>.25 or abs(pose[2]-prior[2])>.08:return prior,None,reject
    r,J,_=residual(p[~hold],pose,.09);test,_,good=residual(p[hold],pose,.09)
    if len(r)<40 or len(test)<20:return prior,None,reject
    # Cap effective independent observations; shared range/mount systematic
    # components are not separately identifiable by a single 2D sweep.
    I=J.T@J*min(1,30/len(J))/sigma**2
    if np.linalg.matrix_rank(I)<3:return prior,None,reject
    P=np.linalg.inv(I);std=np.sqrt(np.diag(P));p90=float(np.quantile(abs(test),.9))
    info=dict(accepted=False,reason='S300 independent held-out or covariance failed',train=len(r),holdout=len(test),
              holdout_fraction=float(good.mean()),held_p90_m=p90,held_median_m=float(np.median(abs(test))),
              geometry_eigenvalues=np.linalg.eigvalsh(I).tolist(),observed_fit_std=std.tolist(),candidate=pose.tolist())
    if p90>2.5*sigma or info['held_median_m']>sigma or good.mean()<.5 or max(std[:2])>.03 or std[2]>.02:
        return prior,None,info
    # Association/installed calibration and timestamp must be qualified by
    # the caller before any new absolute pose is consumed as an external factor.
    info.update(fit_valid=True,reason='S300 measured geometry candidate; integration qualification required')
    return pose,P,info


def stationary_anchor(sweeps,reference,prediction,timestamps,*,stationary,mount_covariance=None):
    """Two timestamped measured stationary sweeps; no inferred mount precision.

    The controller must establish stationarity by actual encoder/IMU evidence,
    and supply the calibrated common systematic covariance in the base frame.
    Return a pose/covariance only when both independent fits are consistent.
    """
    prior=np.asarray(prediction,float);stamps=np.asarray(timestamps,float)
    if (not stationary or len(sweeps)!=2 or stamps.shape!=(2,) or not np.isfinite(stamps).all()
            or stamps[1]-stamps[0]<CONFIG['sensors'][1]['response_time_s']):
        return prior,None,dict(accepted=False,reason='Independent stationary S300 timestamps required')
    if mount_covariance is None:
        return prior,None,dict(accepted=False,reason='Common S300 mount calibration covariance not established')
    M=np.asarray(mount_covariance,float)
    if M.shape!=(3,3) or not np.isfinite(M).all() or not np.allclose(M,M.T) or np.min(np.linalg.eigvalsh(M))<=0:
        raise ValueError('Calibrated positive-definite S300 mount covariance required')
    a,A,first=estimate(sweeps[0],reference,prior);b,B,second=estimate(sweeps[1],reference,prior)
    info=dict(accepted=False,reason='Independent stationary S300 fits unavailable',first=first,second=second)
    if A is None or B is None:return prior,None,info
    delta=b-a;delta[2]=(delta[2]+np.pi)%(2*np.pi)-np.pi
    nis=float(delta@np.linalg.solve(A+B,delta));info['repeat_innovation_squared']=nis
    if nis>11.345:
        info['reason']='Independent stationary S300 fits disagree';return prior,None,info
    # Keep the second actual fit, retaining common mount uncertainty and
    # no statistical precision gain merely from two correlated scans.
    C=A+B+M
    info.update(accepted=True,reason='Two stationary measured S300 anchors consistent; common covariance retained',covariance=C.tolist())
    return b,C,info
