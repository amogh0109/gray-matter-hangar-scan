"""Conditional information of geometrically visible CALITAR wall corners.

Uses no rendered pixels, true pose sensor observations or surveyed marker data.
All covariance values are illustrative sensitivities, not device calibration.
"""
import json
from pathlib import Path

import numpy as np

from research.industrial.release11.fiducial_visibility import candidate_patches, eye, FX, FY
from research.industrial.release11.pose_anchor_bench import observation_covariance, _perturb, _project


def study(x, shared_sigma, independent_board_sigma, use_s300):
    cam,forward,right,down=eye([x,0.,np.pi])
    T=np.eye(4)
    T[:3,:3]=np.column_stack((right,down,forward))
    T[:3,3]=cam
    K=np.array([[FX,0.,960.],[0.,FY,540.],[0.,0.,1.]])
    patches=candidate_patches()
    p=np.vstack([patches[i]['code'] for i in (0,3)])  # 9/9 clear corner/midpoint probes
    jac=np.empty((2*len(p),6))
    for i in range(6):
        step=np.zeros(6)
        step[i]=1e-6
        jac[:,i]=((_project(_perturb(T,step),p,K)[0]-_project(_perturb(T,-step),p,K)[0])/2e-6).ravel()
    survey=np.eye(3*len(p))*.0001**2 + np.kron(np.ones((len(p),len(p))),np.eye(3)*shared_sigma**2)
    for i in range(2):
        survey[12*i:12*i+12,12*i:12*i+12]+=np.kron(np.ones((4,4)),np.eye(3)*independent_board_sigma**2)
    cov=observation_covariance(T,p,K,survey,np.eye(2*len(p))*.2**2)
    info=jac.T@np.linalg.solve(cov,jac)
    rank=int(np.linalg.matrix_rank(info))
    if use_s300:
        # Source is the previous measured launch fit's conditional uncertainty.
        # Transplant solely as a hypothetical independent update sensitivity;
        # no claim of identical geometry or independent errors at new stops.
        info[0,0]+=1/.0021949329**2
        info[5,5]+=1/.0006191287**2
    cov=np.linalg.inv(info)
    return dict(candidate_x_m=x,shared_survey_sigma_mm=1000*shared_sigma,
                per_board_translation_sigma_mm=1000*independent_board_sigma,conditional_s300_prior=use_s300,
                camera_xyz_sigma_mm=(1000*np.sqrt(np.diag(cov)[:3])).tolist(),
                rotation_world_xyz_sigma_mrad=(1000*np.sqrt(np.diag(cov)[3:])).tolist(),
                largest_position_sigma_mm=float(1000*np.sqrt(np.linalg.eigvalsh(cov[:3,:3])[-1])),
                largest_rotation_sigma_mrad=float(1000*np.sqrt(np.linalg.eigvalsh(cov[3:,3:])[-1])),
                rank=rank)


if __name__=='__main__':
    results=[study(x,shared,board,prior) for x in (-37.,-37.5)
             for shared,board in ((.0002,.0002),(.001,.0005)) for prior in (False,True)]
    receipt=dict(scope='linearized geometry sensitivity only; two visible candidate tag corners, no measurements or sensor render',results=results)
    out=Path('F:/GrayMatter-runs/mobile-energy/gocator-study/fiducial-conditioning.json')
    with out.open('x',encoding='utf8') as f:
        json.dump(receipt,f,indent=2)
    print(json.dumps(results,indent=2))
