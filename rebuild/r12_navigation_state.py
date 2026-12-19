"""Robot-owned measured navigation state for R12's absolute sensor anchor API."""
import numpy as np

from .r09_registration import OdometryPrior, planar_matrix, measured_patch
from .r08_optical import STRESS
from .r12_registration import corrected_base


def _covariance(value,size):
    m=np.asarray(value,float)
    if m.shape!=(size,size) or not np.isfinite(m).all() or not np.allclose(m,m.T,atol=1e-10,rtol=0):
        raise ValueError('Missing or invalid measured pose covariance')
    np.linalg.cholesky(m)
    return m.copy()


class CorrelatedOdometry(OdometryPrior):
    """One accepted absolute map covariance, propagated with measured deltas."""
    def __init__(self,pose,covariance=None):
        super().__init__(pose)
        self.anchor_covariance=(np.diag(self.sigmas[:3]**2) if covariance is None else _covariance(covariance,3))

    def base_covariance(self):
        J=self.jacobian
        W=J[:,3:]*self.sigmas[3:]
        return J[:,:3]@self.anchor_covariance@J[:,:3].T+W@W.T

    def camera_covariance(self,base_pose,camera,encoder_sigmas=(.0001,.0002)):
        if not np.allclose(base_pose,self.pose,atol=1e-7,rtol=0):
            raise ValueError('Corrected pose and covariance datum disagree')
        lever=np.asarray(camera,float)[:2,3]-self.pose[:2]
        A=np.zeros((6,3)); A[0,0]=A[1,1]=A[5,2]=1.; A[:2,2]=[-lever[1],lever[0]]
        t,r=np.asarray(encoder_sigmas,float)
        mount=[np.hypot(t,STRESS['mount_translation_sigma_m'])]*3+[np.hypot(r,STRESS['mount_rotation_sigma_rad'])]*3
        return A@self.base_covariance()@A.T+np.diag(np.square(mount))


class NavigationState:
    """Raw chain for independent innovation; correlated accepted map chain for control.

    Sensor capture reads registration_inputs and returns gate+actual measured
    XYZ. Only controller calls consume after that return. A gate is an
    absolute map update, not an increment or independent additional factor.
    """
    def __init__(self,pose):
        self.raw=OdometryPrior(pose)
        self.corrected=CorrelatedOdometry(pose)
        self.previous=None
        self.keyframes=[]
        self.anchor_count=0
        self.last_capture_t=None
        self.capture_mode='track'

    def update(self,delta,wheel_delta=None):
        self.raw.update(delta,wheel_delta)
        self.corrected.update(delta,wheel_delta)

    def registration_inputs(self,raw_camera,raw_base,encoder_sigmas=(.0001,.0002)):
        """Keyword arguments for r12_sensor.register_depth, excluding image/map."""
        if not np.allclose(raw_base,self.raw.pose,atol=1e-7,rtol=0):
            raise ValueError('Raw pose and independent odometry datum disagree')
        raw_camera=np.asarray(raw_camera,float)
        if self.capture_mode not in ('track','relocalize'):
            raise ValueError('External mode requires independently qualified landmark input')
        prediction=planar_matrix(self.corrected.pose)@np.linalg.inv(planar_matrix(self.raw.pose))@raw_camera
        return dict(raw_camera=raw_camera.copy(),raw_base=self.raw.pose.copy(),
                    raw_covariance=self.raw.camera_covariance(self.raw.pose,raw_camera,encoder_sigmas),mode=self.capture_mode,
                    prediction=prediction,tracking_covariance=self.corrected.camera_covariance(self.corrected.pose,prediction,encoder_sigmas),
                    previous=self.previous,keyframes=tuple(self.keyframes))

    def consume(self,t,record,raw_camera,points=None):
        """Commit each validated capture once; no change from rejected gates.

        points are actual newly registered world XYZ supplied by capture; a
        bounded subset is retained for subsequent held-out keyframe checks.
        Optional None is only for metadata diagnostics, never live capture.
        """
        if not np.isfinite(t) or (self.last_capture_t is not None and t<=self.last_capture_t):
            raise ValueError('Duplicate or out-of-order map anchor consumption')
        if points is not None and (not np.isfinite(record.get('t',np.nan)) or abs(record['t']-t)>1e-7):
            raise ValueError('Capture timestamp and received measurement disagree')
        if not record['accepted']:
            if points is not None and np.asarray(points).shape!=(0,3):
                raise ValueError('Rejected observation contains retained XYZ')
            self.last_capture_t=float(t)
            return False
        if record.get('update_contract')!='absolute map-frame SE(2) state; consume once':
            raise ValueError('Unqualified absolute map anchor contract')
        anchor=np.asarray(record.get('updated_base_estimate'),float)
        T=np.asarray(record.get('estimated_world_T_camera'),float)
        if anchor.shape!=(3,) or T.shape!=(4,4) or not np.isfinite(np.r_[anchor,T.ravel()]).all():
            raise ValueError('Missing accepted map/optical estimate')
        expected=corrected_base(self.raw.pose,np.asarray(raw_camera,float),T)
        if not np.allclose(anchor,expected,atol=1e-7,rtol=0):
            raise ValueError('Absolute anchor inconsistent with accepted optical transform')
        _covariance(record.get('posterior_covariance'),6)
        new=CorrelatedOdometry(anchor,_covariance(record.get('updated_base_covariance'),3))
        previous=None
        if points is not None:
            p=np.asarray(points)
            if p.ndim!=2 or p.shape[1]!=3 or not len(p) or len(p)!=record['points'] or not np.isfinite(p).all():
                raise ValueError('Accepted native XYZ evidence disagrees with anchor')
            if len(p)>=12:
                p=p[::max(1,len(p)//5000)]
                local=(p-T[:3,3])@T[:3,:3]
                previous=measured_patch(local,T)
        self.corrected=new
        self.previous=previous
        if previous is not None:
            self.keyframes=[*self.keyframes,previous][-8:]
        self.anchor_count+=1
        self.last_capture_t=float(t)
        return True
