"""Estimate planar registration solely from camera measurements and fixed PLY."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.ndimage import median_filter

from .mobile_rig import CAMERA
from .mobile_scan_sensor import vectors


def deproject(pixel, depth_mm):
    return vectors(pixel)*(depth_mm[:,None]*.001)+CAMERA


def world(local, pose):
    x,y,yaw = pose
    c,s = np.cos(yaw),np.sin(yaw)
    return local @ np.array([[c,s,0],[-s,c,0],[0,0,1]])+[x,y,0.]


def foreground(pixel, image, dense):
    """Screen depth in image space, preserving the original pixel depth."""
    good = image>0
    if dense:
        med = median_filter(image,size=5,mode='nearest')
        # Only select a measured center pixel near its local depth consensus.
        good &= (np.abs(image.astype(float)-med)<=np.maximum(3,med*.011))
    p,z = pixel[good],image[good]
    local = deproject(p,z)
    keep = local[:,2]>.055
    return p[keep],z[keep],local[keep]


def interior(points, stations):
    """Reject mapped low shell, stair envelope and estimated scanner heads."""
    keep = ((np.abs(points[:,0]) < 39.65) & (np.abs(points[:,1]) < 35.65) &
            (points[:,2]>.055) & ~((points[:,0]>35.15)&(points[:,1]>23.75)))
    if stations is not None and keep.any():
        keep[keep] = stations.query(points[keep])[0]>.42
    return keep


class SupportFilter:
    """Optional GST envelope from measured registration and catalog dimensions."""
    def __init__(self,report):
        self.enabled=report.get('layout') in ('trial-p40-gst','trial-p40-gst-multi')
        acq=report.get('acquisition',{})
        if not self.enabled:
            if acq.get('support_check'):
                raise ValueError('Unknown support configuration')
            return
        self.eyes=np.asarray([s['xyz'] for s in report['stations']],float)
        margin=float(acq.get('fixture_margin_m',np.nan))
        if (self.eyes.shape!=(16,3) or not np.isfinite(self.eyes).all() or
                report.get('model')!='Leica ScanStation P40' or not np.isfinite(margin)
                or margin<0 or acq.get('support_check')!='physics-seating.json'):
            raise ValueError('Missing GST estimated centers or fixture allowance')
        # Registration permits 250 mm horizontal correction and 55 mrad yaw.
        # Max horizontal distance to a native pixel < 4.6 m at 3 m axial depth.
        # Preserve a further 180 mm for assumed two-sigma oblique depth noise.
        self.margin=margin+.18
        self.guard=self.margin+.25+.055*4.6+.001

    def keep(self,points,*,final=False):
        if not self.enabled:
            return np.ones(len(points),bool)
        if final:
            from research.industrial.p40_gst_checks import keep_measured
            return keep_measured(points,self.eyes,self.margin)
        # Full-radius envelope before fitting. The tapered support mask can
        # change radius discontinuously, so pad its maximum cross section.
        keep=np.ones(len(points),bool)
        if not len(points):
            return keep
        radius=.54+self.guard
        lo,hi=points[:,:2].min(0)-radius,points[:,:2].max(0)+radius
        for eye in self.eyes:
            if np.any(eye[:2]<lo) or np.any(eye[:2]>hi):
                continue
            depth=eye[2]-points[:,2]
            inside=(depth>=-.15-self.margin)&(depth<=1.654+self.margin)
            keep[inside]&=np.linalg.norm(points[inside,:2]-eye[:2],axis=1)>radius
        return keep


class Alignment:
    """Fit sparse fixed points to local planes in denser measured camera data."""
    def __init__(self, fixed):
        self.xyz = fixed[fixed[:,2]<2.4].astype(float)
        self.tree = cKDTree(self.xyz)

    def fit(self, local, odom):
        info = dict(method='odometry',anchors=0)
        if len(local)<60 or len(self.xyz)<20:
            return odom,info
        # Limit fixed queries by measured footprint. Freeze held-out points.
        observed = world(local,odom)
        center = observed.mean(axis=0)
        radius = np.linalg.norm(observed-center,axis=1).max()+.25
        ids = np.asarray(sorted(self.tree.query_ball_point(center,radius)),int)
        if len(ids)<20:
            return odom,info
        tree = cKDTree(local)
        def body(q):
            return world(self.xyz[ids]-[q[0],q[1],0],(0.,0.,-q[2]))
        start = tree.query(body(odom))[0]
        ids = ids[start<.21]
        if len(ids)<20:
            return odom,info
        k = min(160,max(14,len(local)//160))
        def match(q):
            fixed = body(q)
            d,i = tree.query(fixed,k=k)
            pts = local[i]
            mean = pts.mean(axis=1)
            centered = pts-mean[:,None,:]
            val,vec = np.linalg.eigh(centered.transpose(0,2,1)@centered)
            normals = vec[:,:,0]
            residual = np.sum(normals*(fixed-mean),axis=1)
            good = ((d[:,0]<.205)&(d[:,-1]<.27)&(val[:,1]>.0001)&
                    (val[:,0]<.48*val[:,1]))
            return fixed,normals,residual,good
        test = np.arange(len(ids))%4==0
        def error(q):
            _,_,res,good = match(q)
            return float(np.mean(np.where(good,np.minimum(np.abs(res),.10),.10)[test]))
        pose = odom.copy()
        for _ in range(12):
            pts,n,res,ok = match(pose)
            train = ok & ~test
            info['anchors'] = int(train.sum())
            if info['anchors']<12:
                return odom,info
            arm = world(pts[train],(0.,0.,pose[2]))
            normal = world(n[train],(0.,0.,pose[2]))
            a = np.column_stack((normal[:,:2],arm[:,0]*normal[:,1]-arm[:,1]*normal[:,0]))
            r = res[train]
            weights = 1/(1+(r/.060)**2)
            system = a.T*weights
            prior = np.diag([.12,.12,15.])
            step = np.linalg.solve(system@a+prior,system@r-prior@(pose-odom))
            pose += step
            if np.linalg.norm(pose[:2]-odom[:2])>.24 or abs(pose[2]-odom[2])>.05:
                return odom,info
            if np.linalg.norm(step)<.0003:
                break
        before,after = error(odom),error(pose)
        info.update(validation_before_m=before,validation_after_m=after)
        if after<before*.98 and after<.067:
            info['method']='fixed plane ICP'
            return pose,info
        return odom,info
