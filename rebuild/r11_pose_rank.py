"""Measured-map observability for a stationary rover and wrist view sequence.

No scene or evaluation dependencies. Use only estimated transforms, measured
points/normals and existing planner-approved candidate visibility/clearance.
This module predicts conditional registration information; it never moves a
robot, creates point measurements or authorizes an exposure/merge.
"""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Factor:
    cells: np.ndarray
    jacobian: np.ndarray
    weights: np.ndarray


def point_plane_factors(points, normals, T, base_xy, sigma_m, *, residual=None, cell_m=.05):
    """Joint base SE(2), shared optical 6D error and axial scale sensitivities.

    Inputs are world points from actual measurements/map witnesses. Camera
    orientation is estimated. Normal sign does not change information.
    One row per fixed-map cell limits within-frame spatial correlation.
    For a candidate, omit residual and use a stated assumed noise scale.
    """
    p,n=np.asarray(points,float),np.asarray(normals,float)
    T,base=np.asarray(T,float),np.asarray(base_xy,float)
    if (p.ndim!=2 or p.shape[1]!=3 or n.shape!=p.shape or not len(p) or T.shape!=(4,4)
            or base.shape!=(2,) or not np.isfinite(np.r_[p.ravel(),n.ravel(),T.ravel(),base,sigma_m,cell_m]).all()
            or min(sigma_m,cell_m)<=0 or not np.allclose(np.linalg.norm(n,axis=1),1.,atol=1e-4)):
        raise ValueError('Invalid measured observability inputs')
    # Translation/yaw perturb the entire parked base about its floor datum.
    q=p-np.r_[base,0.]
    b=np.column_stack((n[:,:2],np.cross(q,n)[:,2]))
    local=(p-T[:3,3])@T[:3,:3]
    nn=n@T[:3,:3]
    j=np.column_stack((b,nn,np.cross(local,nn),np.einsum('ij,ij->i',local,nn)))
    cells=np.floor(p/cell_m).astype(np.int64)
    _,first=np.unique(cells,return_index=True,axis=0)
    weight=np.full(len(p),1/sigma_m**2)
    if residual is not None:
        r=np.asarray(residual,float)
        if r.shape!=(len(p),) or not np.isfinite(r).all():
            raise ValueError('Invalid measured residual')
        weight/=1+(r/(2*sigma_m))**2
    return Factor(cells[first],j[first],weight[first])


def information(factors, *, effective_samples=250, shared_cells=True):
    """Cap effective observations; also discount common measured map cells.

    This conservative weighting is a correlation sensitivity, not a fitted
    stochastic model. Independent frame covariance would be optimistic.
    """
    factors=list(factors)
    if not factors or effective_samples<=0:
        raise ValueError('Need supported geometry')
    if not shared_cells:
        return sum(f.jacobian.T@(f.jacobian*(f.weights*min(1.,effective_samples/len(f.cells)))[:,None])
                   for f in factors),sum(len(f.cells) for f in factors)
    cells=np.concatenate([f.cells for f in factors])
    jac=np.concatenate([f.jacobian for f in factors])
    weights=np.concatenate([f.weights for f in factors])
    unique,idx,counts=np.unique(cells,return_inverse=True,return_counts=True,axis=0)
    weight=weights/counts[idx]*min(1.,effective_samples/len(unique))
    return jac.T@(jac*weight[:,None]),len(unique)


def summarize(factors, base_prior, optical_sigmas, *, working_lever_m, fixed_frame_covariance=None,
              effective_samples=250, shared_cells=True):
    """Conditional common base posterior with correlated wrist nuisance states.

    optical_sigmas = [tx,ty,tz,rx,ry,rz,axial_scale] in SI and fraction.
    fixed_frame_covariance, if known, is the independent map-frame SE(2)
    covariance at the base datum. Absent map-frame evidence leaves results
    conditional, never a metrology pass. Per-frame joint uncertainty remains
    separate from this common-base covariance (camera chain must propagate it).
    """
    prior=np.asarray(base_prior,float)
    sigma=np.asarray(optical_sigmas,float)
    if prior.shape!=(3,3) or sigma.shape!=(7,) or np.any(sigma<=0) or working_lever_m<=0:
        raise ValueError('Invalid pose/nuisance covariance')
    np.linalg.cholesky(prior)
    H,cells=information(factors,effective_samples=effective_samples,shared_cells=shared_cells)
    # Separate physical geometric constraints from prior regularization.
    eig=np.linalg.eigvalsh(H[:3,:3])
    rank=int(np.count_nonzero(eig>max(1e-12,eig[-1]*1e-6)))
    Hn=H[3:,3:]+np.diag(1/sigma**2)
    marginal=H[:3,:3]-H[:3,3:]@np.linalg.solve(Hn,H[3:,:3])
    posterior=np.linalg.inv(marginal+np.linalg.inv(prior))
    if fixed_frame_covariance is not None:
        frame=np.asarray(fixed_frame_covariance,float)
        if frame.shape!=(3,3) or np.linalg.eigvalsh(frame)[0]<-1e-14:
            raise ValueError('Invalid independent measured map-frame covariance')
        posterior+=frame
    # Max XY uncertainty at a circle of possible surface point levers; no
    # arbitrary object geometry or reference STL used to set that radius.
    point=[]
    for a in np.linspace(0,2*np.pi,72,endpoint=False):
        J=np.array([[1.,0.,-working_lever_m*np.sin(a)],
                    [0.,1.,working_lever_m*np.cos(a)]])
        point.append(np.linalg.eigvalsh(J@posterior@J.T)[-1])
    return dict(cells=int(cells),base_geometry_rank=rank,geometry_eigenvalues=eig.tolist(),
                marginal_information_eigenvalues=np.linalg.eigvalsh(marginal).tolist(),
                base_covariance=posterior.tolist(),base_std_mm_mrad=(1000*np.sqrt(np.diag(posterior))).tolist(),
                point_worst_std_mm=float(1000*np.sqrt(max(point))),
                status='CONDITIONAL_ON_MAP_FRAME' if fixed_frame_covariance is None else 'DIAGNOSTIC')


def rank_candidates(current, candidates, base_prior, optical_sigmas, *, working_lever_m,
                    fixed_frame_covariance=None):
    """Return candidates in conditional uncertainty-reduction order.

    Each candidate is (identifier, Factor) computed from measured-map
    witnesses after external visibility, clearance, trajectory and IK gates.
    A high rank never substitutes for those checks or subsequent observations.
    """
    result=[]
    current=list(current)
    baseline=(summarize(current,base_prior,optical_sigmas,working_lever_m=working_lever_m,
                        fixed_frame_covariance=fixed_frame_covariance) if current else None)
    for identifier,factor in candidates:
        diag=summarize([*current,factor],base_prior,optical_sigmas,
                       working_lever_m=working_lever_m,fixed_frame_covariance=fixed_frame_covariance)
        gain=None if baseline is None else baseline['point_worst_std_mm']-diag['point_worst_std_mm']
        improves=(baseline is None or diag['base_geometry_rank']>baseline['base_geometry_rank'] or
                  (diag['base_geometry_rank']==baseline['base_geometry_rank'] and gain>1e-8))
        result.append(dict(id=identifier,improves=improves,point_sigma_gain_mm=gain,**diag))
    return sorted(result,key=lambda item:(not item['improves'],-item['base_geometry_rank'],item['point_worst_std_mm']))


def precision_gate(diagnostic, required_point_std_mm):
    """Report an explicit hold reason; no numerical precision from rank alone."""
    if not np.isfinite(required_point_std_mm) or required_point_std_mm<=0:
        raise ValueError('Require an explicit validated precision allocation')
    if diagnostic['base_geometry_rank']<3:
        return 'HOLD_UNOBSERVABLE'
    if diagnostic['point_worst_std_mm']>required_point_std_mm:
        return 'HOLD_WEAK_INFORMATION'
    if diagnostic['status']=='CONDITIONAL_ON_MAP_FRAME':
        return 'HOLD_MAP_COVARIANCE_UNKNOWN'
    return 'BASE_DIAGNOSTIC_WITHIN_ALLOCATION'


def moving_summary(factors, pose_jacobians, base_prior, wheel_sigmas, optical_sigmas, *, working_lever_m,
                   effective_samples=250):
    """Conditional plan sensitivity including common persistent wheel gains.

    Each pose_jacobian maps the same initial base SE(2) and four wheel gain
    uncertainties to that view's SE(2). Supply from measured odometry in a
    live fit; planned route sensitivity is only candidate prediction. All
    factors use their own local base datum, common optical nuisance states
    and the same fixed measured map. No independent pose reset between views.
    """
    factors=list(factors); J=[np.asarray(j,float) for j in pose_jacobians]
    if len(factors)!=len(J) or any(j.shape!=(3,7) or not np.isfinite(j).all() for j in J):
        raise ValueError('Expected one measured or planned pose Jacobian per view')
    base=np.asarray(base_prior,float); wheel=np.asarray(wheel_sigmas,float); optical=np.asarray(optical_sigmas,float)
    if base.shape!=(3,3) or wheel.shape!=(4,) or optical.shape!=(7,) or np.any(np.r_[wheel,optical]<=0):
        raise ValueError('Expected SI base, wheel and optical uncertainty')
    expanded=[Factor(f.cells,np.column_stack((f.jacobian[:,:3]@j,f.jacobian[:,3:])),f.weights)
              for f,j in zip(factors,J)]
    H,cells=information(expanded,effective_samples=effective_samples,shared_cells=True)
    P=np.zeros((14,14))
    P[:3,:3]=base; P[3:7,3:7]=np.diag(wheel**2); P[7:,7:]=np.diag(optical**2)
    np.linalg.cholesky(P)
    cov=np.linalg.inv(H+np.linalg.inv(P))
    out=[]
    for j in J:
        post=j@cov[:7,:7]@j.T
        bound=[]
        for angle in np.linspace(0,2*np.pi,72,endpoint=False):
            g=np.array([[1.,0.,-working_lever_m*np.sin(angle)],[0.,1.,working_lever_m*np.cos(angle)]])
            bound.append(np.linalg.eigvalsh(g@post@g.T)[-1])
        out.append(dict(base_covariance=post.tolist(),base_std_mm_mrad=(1000*np.sqrt(np.diag(post))).tolist(),
                        point_worst_std_mm=float(1000*np.sqrt(max(bound)))))
    return dict(status='CONDITIONAL_MOVING_GEOMETRY',cells=int(cells),by_view=out,
                final_point_std_mm=out[-1]['point_worst_std_mm'],
                common_initial_base_information_eigenvalues=np.linalg.eigvalsh(H[:3,:3]).tolist())
