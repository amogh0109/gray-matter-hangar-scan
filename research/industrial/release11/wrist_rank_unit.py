"""Mathematical unit test for rank and duplicate-cell weighting only."""
import numpy as np
from rebuild.r11_pose_rank import point_plane_factors, information, summarize, precision_gate, rank_candidates, moving_summary


def main():
    T=np.eye(4)
    T[:3,3]=[0.,0.,1.]
    a=np.linspace(-1,1,21)
    p=np.c_[np.full_like(a,2.),a,np.ones_like(a)]
    f=point_plane_factors(p,np.broadcast_to([1.,0.,0.],p.shape),T,[0.,0.],.003)
    p=np.c_[a,np.full_like(a,2.),np.ones_like(a)]
    g=point_plane_factors(p,np.broadcast_to([0.,1.,0.],p.shape),T,[0.,0.],.003)
    prior=np.diag([.02**2,.02**2,.005**2])
    nuisance=[.0008]*6+[.0025]
    single=summarize([f],prior,nuisance,working_lever_m=3.)
    two=summarize([f,g],prior,nuisance,working_lever_m=3.)
    assert single['base_geometry_rank']==2 and two['base_geometry_rank']==3
    np.testing.assert_allclose(information([f])[0],information([f,f])[0],rtol=1e-13,atol=1e-8)
    assert precision_gate(single,.8)=='HOLD_UNOBSERVABLE'
    assert precision_gate(two,100)=='HOLD_MAP_COVARIANCE_UNKNOWN'
    ranked=rank_candidates([f],[('parallel-repeat',f),('orthogonal',g)],prior,nuisance,working_lever_m=3.)
    assert ranked[0]['id']=='orthogonal' and ranked[0]['improves'] and not ranked[1]['improves']
    stationary=np.column_stack((np.eye(3),np.zeros((3,4))))
    moving=moving_summary([f,g],[stationary,stationary],prior,[.002]*4,nuisance,working_lever_m=3.)
    np.testing.assert_allclose(moving['by_view'][-1]['base_covariance'],two['base_covariance'],rtol=1e-10,atol=1e-12)
    print('PASS plane rank 2, orthogonal rank 3; repeat invariant; precision and rank gates; moving estimator matches stationary case')


if __name__=='__main__':
    main()
