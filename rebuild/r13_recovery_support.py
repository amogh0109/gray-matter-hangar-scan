"""Measured prior-wrist visibility/observability ranking for recovery views."""
from functools import lru_cache
import numpy as np
from scipy.spatial import ConvexHull
from .r08_optical import slopes,W,H,NEAR,FAR


@lru_cache(maxsize=1)
def inner_aperture():
    # Use measured vendor-calibrated native slope grid, exclude outer 5% per
    # image edge to avoid scheduling a constraint on a fragile image boundary.
    a=slopes().reshape(H,W,2)
    y0,y1=int(.05*H),int(.95*H);x0,x1=int(.05*W),int(.95*W)
    edge=np.concatenate((a[y0,x0:x1:16],a[y1-1,x0:x1:16],a[y0:y1:16,x0],a[y0:y1:16,x1-1]))
    return ConvexHull(edge).equations


def measured_depth_map(camera,reference):
    T=np.asarray(camera,float);a=slopes();bounds=np.column_stack((a.min(0),a.max(0)))
    corners=np.array([[x*z,y*z,z] for x in bounds[0] for y in bounds[1] for z in (NEAR,FAR)])
    fixed=reference.patch(corners@T[:3,:3].T+T[:3,3],.04)
    q=(fixed-T[:3,3])@T[:3,:3];q=q[(q[:,2]>=NEAR)&(q[:,2]<=FAR)]
    if not len(q):return {}
    bins=np.floor(q[:,:2]/q[:,2,None]/.012).astype(np.int32)
    key,inv=np.unique(bins,axis=0,return_inverse=True)
    depth=np.full(len(key),np.inf);np.minimum.at(depth,inv,q[:,2])
    return {tuple(k):float(z) for k,z in zip(key,depth,strict=True)}


def rank(camera,keyframes,base_xy,reference):
    """Only measured accepted keyframe point/normal tuples; prediction only.

    Candidate points must be inside calibrated aperture, range and non-grazing
    viewing angles. One sample per 5 cm cell limits correlated counts. The
    resulting planar information is a planning diagnostic, never acceptance.
    Unknown occlusion, robot reach/collision and independent actual returns
    must be checked by the live controller and registration gate.
    """
    T=np.asarray(camera,float);base=np.asarray(base_xy,float)
    if T.shape!=(4,4) or base.shape!=(2,) or not np.isfinite(T).all():raise ValueError('Estimated candidate pose required')
    # Require independent source support rather than combine large counts from
    # multiple repeated frames at an already ambiguous viewpoint.
    aperture=inner_aperture();results=[];background=measured_depth_map(T,reference)
    for i,k in enumerate(keyframes):
        if k is None:continue
        _,normals,xyz=k;p=np.asarray(xyz,float);n=np.asarray(normals,float)
        local=(p-T[:3,3])@T[:3,:3];z=local[:,2]
        keep=(z>=NEAR)&(z<=FAR)
        if not keep.any():continue
        p=p[keep];n=n[keep];local=local[keep]
        uv=local[:,:2]/local[:,2,None]
        ray=p-T[:3,3];length=np.linalg.norm(ray,axis=1)
        incidence=abs(np.einsum('ij,ij->i',ray,n))/np.maximum(length,1e-9)
        # Smaller angular bins from already measured fixed observations provide
        # a conservative line-of-sight veto. Unknown or foreground-obstructed
        # bins cannot qualify as independent recovery witnesses.
        keys=np.floor(uv/.012).astype(int)
        depth=np.array([background.get(tuple(k),np.inf) for k in keys])
        keep=((uv@aperture[:,:2].T+aperture[:,2])<=0).all(1)&(incidence>.15)&(abs(depth-local[:,2])<=.05)
        p=p[keep];n=n[keep]
        if len(p)<120:continue
        _,sample=np.unique(np.floor(p/.05).astype(np.int32),axis=0,return_index=True)
        p=p[sample];n=n[sample]
        if len(p)<40:continue
        # Planar camera/base yaw acts around floor datum, use conservative
        # existing point-plane residual floor for this predicted information.
        J=np.column_stack((n[:,:2],np.cross(p-np.r_[base,0.],n)[:,2]))
        I=J.T@J*min(1.,250/len(J))/.002**2
        eigen=np.linalg.eigvalsh(I)
        if eigen[0]<=1e-8:continue
        std=np.sqrt(np.diag(np.linalg.inv(I)))
        eligible=max(std[:2])<=.025 and std[2]<=.02
        results.append(dict(keyframe=i,witnesses=len(p),planar_std=std.tolist(),
                            information_eigenvalues=eigen.tolist(),eligible=bool(eligible)))
    results.sort(key=lambda r:(not r['eligible'],max(r['planar_std']),-r['witnesses']))
    return dict(eligible=bool(results and results[0]['eligible']),best=results[0] if results else None,
                candidates=results,qualification='Predicted measured prior-frame support; actual visibility/registration not validated')
