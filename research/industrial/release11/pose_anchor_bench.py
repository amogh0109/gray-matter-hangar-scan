"""Isolated visual pose factor API. No mission data source or scene access."""
import json
from pathlib import Path

import numpy as np
from scipy.linalg import solve_triangular
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def _perturb(T, delta):
    moved = T.copy()
    moved[:3, 3] += delta[:3]
    moved[:3, :3] = Rotation.from_rotvec(delta[3:]).as_matrix() @ T[:3, :3]
    return moved


def _project(T, points, K):
    pc = (points-T[:3, 3]) @ T[:3, :3]
    if np.min(pc[:, 2]) <= 0:
        raise ValueError('Anchor behind camera')
    norm = pc[:, :2]/pc[:, 2:]
    uv = norm @ K[:2,:2].T + K[:2,2]
    return uv, pc


def observation_covariance(T, points, K, survey_covariance, pixel_covariance):
    """Joint projected covariance retains survey correlations across corners."""
    _, pc = _project(T, points, K)
    J = np.zeros((2*len(points), 3*len(points)))
    for i, (x, y, z) in enumerate(pc):
        D = K[:2,:2] @ np.array([[1/z,0,-x/z**2],[0,1/z,-y/z**2]]) @ T[:3,:3].T
        J[2*i:2*i+2,3*i:3*i+3] = D
    return pixel_covariance + J @ survey_covariance @ J.T


def estimate(T0, K, points, pixels, target_ids, survey_covariance, pixel_covariance, held):
    """Fit a local world_T_RGB correction from calibrated, undistorted measurements.

    Points and full covariance come from an external *measured* anchor survey.
    Pixel covariance includes calibrated undistortion and other known errors.
    Caller supplies separated known target IDs and independent holdout mask.
    Returns a diagnostic estimate, never mission or physical authorization.
    """
    T0, K = np.array(T0,float), np.array(K,float)
    points, pixels = np.array(points,float), np.array(pixels,float)
    held, ids = np.array(held,bool), np.asarray(target_ids)
    survey_covariance, pixel_covariance = np.asarray(survey_covariance), np.asarray(pixel_covariance)
    n = len(points)
    assert points.shape==(n,3) and pixels.shape==(n,2) and len(held)==n and len(ids)==n
    for matrix, size in ((survey_covariance,3*n),(pixel_covariance,2*n)):
        if matrix.shape!=(size,size) or not np.isfinite(matrix).all() or not np.allclose(matrix,matrix.T):
            raise ValueError('Invalid observation covariance')
    if len(np.unique(ids[~held]))<2 or np.count_nonzero(~held)<6 or np.count_nonzero(held)<2:
        return dict(status='INSUFFICIENT_ANCHORS_OR_HOLDOUT')
    train, test = np.repeat(~held,2), np.repeat(held,2)
    T=T0.copy()
    for _ in range(3):
        V = observation_covariance(T,points,K,survey_covariance,pixel_covariance)
        L = np.linalg.cholesky(V[np.ix_(train,train)])

        def residual(delta):
            uv,_ = _project(_perturb(T,delta),points,K)
            return solve_triangular(L,(uv-pixels).ravel()[train],lower=True)

        result = least_squares(residual,np.zeros(6),max_nfev=30)
        if not result.success:
            return dict(status='SOLVER_HOLD')
        if np.linalg.norm(result.x[:3])>.3 or np.linalg.norm(result.x[3:])>.15:
            return dict(status='OUTSIDE_LOCAL_FIT')
        T = _perturb(T,result.x)

    # Check the actual final tangent linearization about this corrected frame.
    V = observation_covariance(T,points,K,survey_covariance,pixel_covariance)
    L = np.linalg.cholesky(V[np.ix_(train,train)])
    uv,_ = _project(T,points,K)
    jac = np.empty((2*n,6))
    for i in range(6):
        d=np.zeros(6)
        d[i]=1e-6
        jac[:,i]=((_project(_perturb(T,d),points,K)[0]-_project(_perturb(T,-d),points,K)[0])/2e-6).ravel()
    weighted=solve_triangular(L,jac[train],lower=True)
    _,singular,vt=np.linalg.svd(weighted,full_matrices=False)
    rank=int(np.count_nonzero(singular>singular[0]*1e-8))
    err=(uv-pixels).ravel()[test]
    # Held-out absolute pixel errors are independent of optimizer fitting;
    # target survey uncertainty can still correlate them with training points.
    held_rms=float(np.sqrt(np.mean(err**2)))
    if rank<6:
        return dict(status='UNOBSERVABLE',rank=rank,information_singular_values=singular.tolist())
    cov=(vt.T/singular**2)@vt
    tstd=float(1000*np.sqrt(np.linalg.eigvalsh(cov[:3,:3])[-1]))
    rstd=float(1000*np.sqrt(np.linalg.eigvalsh(cov[3:,3:])[-1]))
    return dict(status='DIAGNOSTIC',rank=rank,world_T_RGB=T.tolist(),covariance=cov.tolist(),
                largest_translation_std_mm=tstd,largest_rotation_std_mrad=rstd,
                information_singular_values=singular.tolist(),held_rms_px=held_rms,
                illustrative_allocation_met=bool(tstd<=.8 and rstd<=.329),
                uncertainty='Conditional on survey, pixel and calibration covariance; excludes unmodelled bias')


def unit_bench():
    """Synthetic arithmetic test only. The oracle never enters estimate()."""
    f=960/np.tan(np.deg2rad(69.4/2))
    K=np.array([[f,0,960.],[0,f,540.],[0,0,1.]])
    T0=np.eye(4)
    T0[:3,3]=[.012,-.006,.01]
    rng=np.random.default_rng(31)
    cases={}
    for distance in (1.,1.5,2.5):
        # Generic mathematical calibration feature geometry, no target CAD,
        # marker pattern, simulation or claim of actual sensor measurements.
        x,y=np.meshgrid(np.linspace(-.1,.1,5),np.linspace(-.08,.08,4))
        local=np.stack((x.ravel(),y.ravel(),np.zeros(x.size)),axis=1)
        p=np.vstack((local+[-.42,0,distance],
                     local@Rotation.from_euler('y',30,degrees=True).as_matrix().T+[.42,.07,distance+.35]))
        ids=np.repeat([0,1],len(local))
        assert np.all((_project(np.eye(4),p,K)[0]>0)&(_project(np.eye(4),p,K)[0]<[1920,1080]))
        held=np.tile(np.arange(len(local))%4==0,2)
        noise_cov=np.eye(2*len(p))*.2**2
        pixels=_project(np.eye(4),p,K)[0] + rng.normal(0,.2,(len(p),2))
        for common in (.0002,.002):
            # Shared survey translation cannot be averaged down over corners.
            survey=np.eye(3*len(p))*.0002**2+np.kron(np.ones((len(p),len(p))),np.eye(3)*common**2)
            result=estimate(T0,K,p,pixels,ids,survey,noise_cov,held)
            assert result['status']=='DIAGNOSTIC' and result['rank']==6
            if common==.002:
                assert result['largest_translation_std_mm']>=1.99 and not result['illustrative_allocation_met']
            cases[f'{distance}m_shared{common*1000}mm']=result
    missing=estimate(T0,K,p,pixels,np.zeros(len(p)),survey,noise_cov,held)
    assert missing['status']=='INSUFFICIENT_ANCHORS_OR_HOLDOUT'
    cases['single_target_rejected']=missing
    return cases


if __name__=='__main__':
    receipt=unit_bench()
    out=Path('F:/GrayMatter-runs/mobile-energy/gocator-study/visual-anchor-unit-v2.json')
    with out.open('x',encoding='utf8') as f:
        json.dump(dict(scope='synthetic mathematical unit test, no scene, sensor or coverage',cases=receipt),f,indent=2)
    print(json.dumps({name:{k:v for k,v in r.items() if k not in ('world_T_RGB','covariance','information_singular_values')} for name,r in receipt.items()},indent=2))
