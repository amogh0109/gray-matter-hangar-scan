"""Measured odometry covariance and robust local registration for R09."""
import math
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from .mobile_rig import CONFIG, RADIUS, RX, RY, wheel_rates
from .r08_optical import STRESS


def rotation2(yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s],[s,c]])


class OdometryPrior:
    """Propagate persistent per-wheel scale uncertainty and launch uncertainty.

    The variables are three launch errors and four unknown wheel gains.
    Each observed incremental rigid motion determines the sensitivity to them.
    The equivalent wheel increments are reconstructed from measured odometry.
    A live controller with actual measured wheel increments can supply them.
    """
    def __init__(self,initial_pose):
        self.pose=np.asarray(initial_pose,dtype=float).copy()
        if self.pose.shape!=(3,) or not np.isfinite(self.pose).all():
            raise ValueError('Expected measured planar pose')
        cfg=CONFIG['test_only']
        self.sigmas=np.array([cfg['initial_xy_sigma_m']]*2+
                     [np.deg2rad(cfg['initial_yaw_sigma_deg'])]+[cfg['encoder_scale_sigma']]*4)
        self.jacobian=np.column_stack((np.eye(3),np.zeros((3,4))))
        self.wheel_map=RADIUS/4*np.array([[1,1,1,1],[1,-1,1,-1],
                           [1/(RX+RY),-1/(RX+RY),-1/(RX+RY),1/(RX+RY)]])

    def update(self,delta,wheel_delta=None):
        delta=np.asarray(delta,dtype=float)
        if delta.shape!=(3,) or not np.isfinite(delta).all():
            raise ValueError('Expected measured local displacement')
        wheel=np.asarray(wheel_rates(*delta) if wheel_delta is None else wheel_delta,dtype=float)
        if wheel.shape!=(4,) or not np.isfinite(wheel).all():
            raise ValueError('Expected measured wheel displacements')
        world=np.eye(3)
        world[:2,:2]=rotation2(self.pose[2])
        advance=world@delta
        transition=np.eye(3)
        transition[:2,2]=[-advance[1],advance[0]]
        self.jacobian=transition@self.jacobian
        self.jacobian[:,3:]+=world@(self.wheel_map*wheel[None,:])
        self.pose+=advance
        self.pose[2]=math.atan2(math.sin(self.pose[2]),math.cos(self.pose[2]))

    def camera_covariance(self,base_pose,camera,encoder_sigmas=(0.0001,0.0002)):
        base=np.asarray(base_pose,float)
        T=np.asarray(camera,float)
        joint=np.asarray(encoder_sigmas,float)
        if (base.shape!=(3,) or T.shape!=(4,4) or joint.shape!=(2,) or
                not np.isfinite(np.r_[base,T.ravel(),joint]).all() or min(joint)<=0):
            raise ValueError('Invalid camera uncertainty inputs')
        lever=T[:2,3]-base[:2]
        chain=np.zeros((6,3))
        chain[0,0]=chain[1,1]=chain[5,2]=1
        chain[:2,2]=[-lever[1],lever[0]]
        S=chain@(self.jacobian*self.sigmas)
        mount=[math.hypot(joint[0],STRESS['mount_translation_sigma_m'])]*3
        mount += [math.hypot(joint[1],STRESS['mount_rotation_sigma_rad'])]*3
        return S@S.T+np.diag(np.square(mount))


def planar_matrix(pose):
    T=np.eye(4)
    T[:2,:2]=rotation2(pose[2])
    T[:2,3]=pose[:2]
    return T


def sequence_check(source,T,previous):
    """Held-out current pixels versus preceding accepted measured frame."""
    if previous is None:
        return dict(status='first anchor')
    cloud=apply(source,T)
    cells=np.floor(source/.05).astype(np.int64)
    cloud=cloud[(cells@np.array([19,31,7]))%5==0]
    if len(cloud)<100:
        return dict(status='no independent overlap')
    tree,normals,points=previous
    d,k=tree.query(cloud,distance_upper_bound=.035)
    keep=np.isfinite(d)
    if keep.sum()<max(100,.12*len(cloud)):
        return dict(status='no independent overlap',points=int(keep.sum()))
    residual=np.abs(np.einsum('ij,ij->i',cloud[keep]-points[k[keep]],normals[k[keep]]))
    median,p90=np.percentile(residual,[50,90])
    return dict(status='consistent' if median<=.006 and p90<=.020 else 'disagreement',
                points=int(keep.sum()),median_mm=float(median*1000),p90_mm=float(p90*1000),
                overlap_fraction=float(keep.mean()))


def apply(points,T):
    return points@T[:3,:3].T+T[:3,3]


def measured_patch(source,T):
    points=apply(source,T)
    tree=cKDTree(points)
    B=points[tree.query(points,k=12)[1]]
    D=B-B.mean(axis=1,keepdims=True)
    eigen,vectors=np.linalg.eigh(D.transpose(0,2,1)@D/12)
    keep=(eigen[:,1]>1e-9)&(eigen[:,0]<.22*eigen[:,1])&(eigen[:,2]<.0064)
    points=points[keep]
    return (cKDTree(points),vectors[keep,:,0],points) if len(points)>=100 else None


class TrajectoryRegistrar:
    """Sequential measured anchor. Propagate only accepted planar corrections."""
    def __init__(self,initial_pose):
        self.raw=OdometryPrior(initial_pose)
        self.corrected=OdometryPrior(initial_pose)
        self.previous=None
        self.anchor_count=0

    def update(self,delta,wheel_delta=None):
        self.raw.update(delta,wheel_delta)
        self.corrected.update(delta,wheel_delta)

    def register(self,source,reference,T,base_pose,encoder_sigmas=(.0001,.0002)):
        # Raw estimated base and optical chain come from the current controller.
        base=np.asarray(base_pose,float)
        yaw_error=math.atan2(math.sin(base[2]-self.raw.pose[2]),math.cos(base[2]-self.raw.pose[2]))
        if np.linalg.norm(base[:2]-self.raw.pose[:2])>.002 or abs(yaw_error)>.001:
            raise ValueError('Odometry stream and camera prior disagree')
        correction=planar_matrix(self.corrected.pose)@np.linalg.inv(planar_matrix(base))
        prediction=correction@T
        cov=self.corrected.camera_covariance(self.corrected.pose,prediction,encoder_sigmas)
        final,gate=align(source,reference,prediction,cov)
        gate['prediction']=prediction.tolist()
        gate['anchor_count']=self.anchor_count
        if not gate['accepted']:
            return T,gate
        check=sequence_check(source,final,self.previous)
        gate['sequence_check']=check
        absolute=np.linalg.norm(final[:3,3]-T[:3,3])
        angle=Rotation.from_matrix(final[:3,:3]@T[:3,:3].T).magnitude()
        gate.update(total_translation_m=float(absolute),total_rotation_rad=float(angle))
        if absolute>.18 or angle>.09:
            gate.update(accepted=False,reason='accumulated correction exceeds absolute bound')
            return T,gate
        if check['status']=='disagreement':
            gate.update(accepted=False,reason='previous measured frame disagreement')
            return T,gate
        # A planar update is sufficient to correct the dominant base drift.
        # Preserve the nominal six-axis encoder/hand-eye chain for the next view.
        yaw=Rotation.from_matrix(final[:3,:3]@prediction[:3,:3].T).as_rotvec()[2]
        center=self.corrected.pose[:2]
        lever=prediction[:2,3]-center
        anchor=np.r_[final[:2,3]-rotation2(yaw)@lever,self.corrected.pose[2]+yaw]
        self.corrected=OdometryPrior(anchor)
        # Reset to the original independent uncertainty floors, not to zero.
        # Carry any larger measured posterior into the next local interval.
        post=np.asarray(gate['posterior_covariance'])
        jac=np.eye(3)
        jac[:2,2]=[lever[1],-lever[0]]
        planar=jac@post[np.ix_([0,1,5],[0,1,5])]@jac.T
        self.corrected.sigmas[:3]=np.maximum(self.corrected.sigmas[:3],np.sqrt(np.diag(planar)))
        self.previous=measured_patch(source,final)
        self.anchor_count+=1
        gate['updated_base_estimate']=anchor.tolist()
        return final,gate


def align(source,reference,T,covariance):
    """Anisotropic measured ICP, with absolute, innovation and holdout gates."""
    C=np.asarray(covariance,float)
    if C.shape!=(6,6) or not np.allclose(C,C.T) or not np.isfinite(C).all():
        raise ValueError('Invalid pose covariance')
    precision=np.linalg.inv(C)
    np.linalg.cholesky(C)
    info=dict(accepted=False,reason='insufficient measured overlap',training=0,holdout=0,
              prior_covariance=C.tolist())
    if len(source)<256:
        return T,info
    if len(source)>24000:
        source=source[np.linspace(0,len(source)-1,24000,dtype=int)]
    p=source@T[:3,:3].T
    center=T[:3,3]
    # Same bounded physical correspondence search as R08.
    gap=min(.18,max(.035,3*(np.sqrt(np.linalg.eigvalsh(C[:3,:3])[-1])+
                            2*np.sqrt(np.linalg.eigvalsh(C[3:,3:])[-1]))))
    dest=reference.patch(p+center,gap+.08)
    if len(dest)<100:
        return T,info
    tree=cKDTree(dest)
    neighbors=dest[tree.query(dest,k=12)[1]]
    delta=neighbors-neighbors.mean(axis=1,keepdims=True)
    vals,vectors=np.linalg.eigh(delta.transpose(0,2,1)@delta/12)
    select=(vals[:,1]>1e-9)&(vals[:,0]<.22*vals[:,1])&(vals[:,2]<.0064)
    if select.sum()<100:
        return T,info
    dest=dest[select]
    normals=vectors[select,:,0]
    tree=cKDTree(dest)
    cells=np.floor(source/.05).astype(np.int64)
    reserved=(cells@np.array([19,31,7]))%5==0
    fit=p[~reserved]
    test=p[reserved]
    info.update(training=len(fit),holdout=len(test),fixed_patch=len(dest))
    if len(test)<48 or len(fit)<160:
        return T,info
    adjust=np.eye(3)
    shift=np.zeros(3)

    def residual(v,gate):
        q=v@adjust.T
        world=q+center+shift
        d,k=tree.query(world,distance_upper_bound=gate)
        keep=np.isfinite(d)
        x=world[keep]-dest[k[keep]]
        normal=normals[k[keep]]
        return np.einsum('ij,ij->i',x,normal),np.column_stack((normal,np.cross(q[keep],normal))),keep

    before,_,hold=residual(test,gap)
    if len(before)<48:
        return T,info
    for gate in np.linspace(gap,max(.028,min(.055,gap)),8):
        e,J,_=residual(fit,gate)
        if len(e)<120:
            return T,info
        scale=np.clip(np.median(abs(e))*1.48,.002,.02)
        weight=1/(1+(e/(2*scale))**2)
        weight*=min(1,250/len(e))/scale**2
        information=J.T@(J*weight[:,None])
        hessian=information+precision
        state=np.r_[shift,Rotation.from_matrix(adjust).as_rotvec()]
        step=np.linalg.solve(hessian,-J.T@(weight*e)-precision@state)
        shift+=step[:3]
        adjust=Rotation.from_rotvec(step[3:]).as_matrix()@adjust
    after,_,still=residual(test[hold],gap)
    loss=np.full(len(before),gap)
    loss[still]=abs(after)
    posterior=np.linalg.inv(hessian)
    post=np.sqrt(np.diag(posterior))
    state=np.r_[shift,Rotation.from_matrix(adjust).as_rotvec()]
    nis=float(state@precision@state)
    # Six-dimensional 99% chi-square bound. Absolute displacement and
    # posterior caps are the same as R08. The gates cannot be waived.
    median=float(np.median(loss))
    initial=float(np.median(abs(before)))
    p90=float(np.percentile(loss,90))
    info.update(holdout_overlap=len(before)/len(test),held_before_mm=initial*1000,
                held_after_mm=median*1000,held_p90_mm=p90*1000,
                translation_m=float(np.linalg.norm(shift)),rotation_rad=float(np.linalg.norm(state[3:])),
                correction=state.tolist(),innovation_squared=nis,posterior_std=post.tolist(),
                posterior_covariance=posterior.tolist(),normal_rank=int(np.linalg.matrix_rank(J,tol=.01)),
                geometry_eigenvalues=np.linalg.eigvalsh(information).tolist())
    if np.linalg.norm(shift)>.18 or np.linalg.norm(state[3:])>.09 or nis>16.812:
        info['reason']='correction exceeds motion prior'
    elif len(before)<.12*len(test) or np.mean(still)<.8:
        info['reason']='insufficient independent overlap'
    elif median>.006 or median>initial+.00025 or p90>.02:
        info['reason']='held-out measurement disagreement'
    elif max(post[:3])>.012 or max(post[3:])>.009:
        info['reason']='poorly constrained residual pose'
    else:
        result=T.copy()
        result[:3,:3]=adjust@T[:3,:3]
        result[:3,3]+=shift
        info.update(accepted=True,reason='validated measured overlap')
        return result,info
    return T,info
