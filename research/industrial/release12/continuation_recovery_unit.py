"""Fast policy/geometry admission checks for the isolated R13 successor."""
from types import SimpleNamespace

import numpy as np

from rebuild.r13_mobile_recovery import DistinctBudget, DistinctMission, DistinctStripController


def run():
    policy=DistinctBudget(rejects=2,recoveries=3,no_progress=6)
    mission=SimpleNamespace(choose=lambda pose,reason:'ordinary measured alternative')
    control=SimpleNamespace(localizing=False,policy=policy,mission=mission,pose=np.zeros(3),
        registrar=SimpleNamespace(raw=SimpleNamespace(pose=np.zeros(3))),robot=None,
        active=SimpleNamespace(choose=lambda *args:None),log={'replans':[]})
    assert DistinctStripController.choose_job(control,'held')=='ordinary measured alternative'
    assert policy.recoveries==3 and policy.empty_searches==1 and not policy.stop()
    assert DistinctStripController.choose_job(control,'held') is None
    assert policy.recoveries==3 and policy.empty_searches==2 and 'bounded searches' in policy.stop()
    policy=DistinctBudget(rejects=2,recoveries=3,no_progress=6)
    control.policy=policy;control.active.choose=lambda *args:{'row':1}
    assert DistinctStripController.choose_job(control,'held')=={'row':1}
    assert policy.recoveries==4 and control.localizing and policy.empty_searches==0
    # A dispatched fourth attempt is allowed to produce an actual outcome.
    policy.outcome(capture=True,accepted=True,novel=True,weak=False,recovery=True)
    assert policy.recoveries==0 and not policy.stop()
    mission=DistinctMission.__new__(DistinctMission)
    T=np.eye(4)
    mission.failed=[(np.zeros(2),np.ones(3),0.,T.tolist())]
    job=dict(xy=[.1,0],aim=[1.,1.,1.],yaw=0.,localization_camera=T.tolist())
    assert mission.repeated(job)
    alternate=T.copy();alternate[:3,:3]=[[1.,0.,0.],[0.,0.,-1.],[0.,1.,0.]]
    assert not mission.repeated(dict(job,localization_camera=alternate.tolist()))
    # Small accepted contributions can continue a local strip without a
    # material-novelty budget reset; three such outcomes force reconsideration.
    policy=DistinctBudget();control.policy=policy;control.localizing=False
    control.mission=SimpleNamespace(last_novel=False,last_new_cells=6)
    for _ in range(2):
        policy.outcome(capture=True,accepted=True,novel=False,weak=False)
        assert DistinctStripController.continue_strip(control,{'accepted':True})
    policy.outcome(capture=True,accepted=True,novel=False,weak=False)
    assert not DistinctStripController.continue_strip(control,{'accepted':True})
    print('PASS separate search/dispatch counters, successful recovery reset, geometric repeat and sparse novelty policy')


if __name__=='__main__':run()
