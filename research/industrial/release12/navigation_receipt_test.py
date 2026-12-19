"""CPU metadata-only replay of the sensor team's exact measured causal receipt."""
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from rebuild.r09_registration import OdometryPrior, rotation2, planar_matrix
from rebuild.r12_registration import map_update
from rebuild.r12_navigation_state import NavigationState
from rebuild.r12_mobile_recovery import RecoveryBudget


RUN=Path('E:/GrayMatter-runs/r11-da6d226372705d7a381b/motion/mr130')
EVIDENCE=Path('E:/GrayMatter-runs/r12-registration-forensic01')


def load(p):
    return json.loads(p.read_bytes())


def exact_camera(gate):
    # Stored measured ICP seed/rigid correction in the original align API.
    T=np.array(gate.get('coarse_pose',gate['prediction']))
    correction=np.array(gate['correction'])
    T[:3,:3]=Rotation.from_rotvec(correction[3:]).as_matrix()@T[:3,:3]
    T[:3,3]+=correction[:3]
    return T


def motion_delta(a,b):
    angle=b[2]-a[2]
    return np.r_[rotation2(a[2]).T@(b[:2]-a[:2]),np.arctan2(np.sin(angle),np.cos(angle))]


def run():
    receipt=load(EVIDENCE/'sequence-replay-full01.json')
    estimates=load(EVIDENCE/'measured-base.json')['estimates']
    tt=np.array([e['t'] for e in estimates]); poses=np.array([e['pose'] for e in estimates])
    first=load(RUN/'00070.json'); cursor=int(np.argmin(abs(tt-first['t'])))
    assert abs(tt[cursor]-first['t'])<1e-4
    raw=np.array(first['prior']); final=np.array(first['estimated_world_T_camera'])
    gate=dict(first); anchor,P=map_update(poses[cursor],raw,final,gate)
    state=NavigationState(poses[cursor]);state.consume(first['t'],gate,raw)
    independent=OdometryPrior(anchor); budget=RecoveryBudget(); checks=[]; strongest_offdiag=0.
    for row in receipt['frames']:
        native=load(RUN/f'{row["frame"]:05d}.json')
        j=int(np.argmin(abs(tt-native['t']))); assert abs(tt[j]-native['t'])<1e-4
        for k in range(cursor,j):
            d=motion_delta(poses[k],poses[k+1]);state.update(d);independent.update(d)
        cursor=j
        np.testing.assert_allclose(state.raw.pose,poses[j],atol=2e-7,rtol=0)
        np.testing.assert_allclose(state.corrected.pose,independent.pose,atol=2e-7,rtol=0)
        G=independent.jacobian;W=G[:,3:]*independent.sigmas[3:]
        expected=G[:,:3]@P@G[:,:3].T+W@W.T
        np.testing.assert_allclose(state.corrected.base_covariance(),expected,atol=1e-12,rtol=1e-10)
        raw_T=np.array(native['prior'])
        state.capture_mode='relocalize' if budget.rejects else 'track'
        args=state.registration_inputs(raw_T,poses[j])
        assert args['mode']==row['mode']
        np.testing.assert_allclose(args['prediction'],planar_matrix(independent.pose)@np.linalg.inv(planar_matrix(poses[j]))@raw_T,atol=2e-7)
        before=state.corrected.pose.copy(); C=state.corrected.base_covariance();count=state.anchor_count
        gate=dict(row['gate'])
        if row['accepted']:
            T=exact_camera(gate);gate.update(estimated_world_T_camera=T.tolist())
            state.consume(native['t'],gate,raw_T)
            anchor=np.array(gate['updated_base_estimate']);P=np.array(gate['updated_base_covariance'])
            independent=OdometryPrior(anchor)
            np.testing.assert_allclose(state.corrected.pose,anchor,rtol=0,atol=1e-12)
            np.testing.assert_allclose(state.corrected.base_covariance(),P,rtol=0,atol=1e-12)
            strongest_offdiag=max(strongest_offdiag,float(np.max(abs(P-np.diag(np.diag(P))))))
            assert state.anchor_count==count+1
            # The exact same accepted record must not be committed twice.
            try:
                state.consume(native['t'],gate,raw_T)
                raise AssertionError('Duplicate anchor accepted')
            except ValueError as exc:
                assert 'out-of-order' in str(exc)
            np.testing.assert_allclose(state.corrected.base_covariance(),P,rtol=0,atol=1e-12)
        else:
            state.consume(native['t'],gate,raw_T)
            np.testing.assert_array_equal(state.corrected.pose,before)
            np.testing.assert_array_equal(state.corrected.base_covariance(),C)
            assert state.anchor_count==count
        # This is only the sensor replay's consecutive-capture diagnostic.
        # Actual progress novelty and physical search budgets remain separate.
        outcome=budget.outcome(capture=True,accepted=row['accepted'],novel=bool(row['new_points']),weak=False,reason=row['reason'])
        checks.append(dict(frame=row['frame'],anchor_count=state.anchor_count,rejects=budget.rejects,
                           stopped=outcome['stop']))
        if outcome['stop']:
            break
    assert checks[-1]['frame']==117 and budget.rejects==6 and state.anchor_count==18
    result=dict(scope='causal receipt metadata handoff only, no new registration or motion',
                receipt_sha256=hashlib.sha256((EVIDENCE/'sequence-replay-full01.json').read_bytes()).hexdigest(),
                frames_checked=len(checks),new_anchors=state.anchor_count-1,duplicate_anchor_rejections=state.anchor_count-1,
                covariance_preserved_max_offdiagonal=strongest_offdiag,stop_frame=checks[-1]['frame'],
                failure_reason=checks[-1]['stopped'],checks=checks)
    out=Path('F:/GrayMatter-runs/mobile-energy/r12-navigation-receipt-check.json')
    with out.open('x',encoding='utf8') as f:json.dump(result,f,indent=2)
    print(json.dumps({k:v for k,v in result.items() if k!='checks'},indent=2))


if __name__=='__main__':run()
