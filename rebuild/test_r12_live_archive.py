"""Host-only integration replay using actual R11 archived native depth."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from .r08_registration import Reference
from .r09_registration import rotation2
from .r09_store import measured
from .r12_live import MR130
from .r12_navigation_state import NavigationState
from .r12_runner import staged_inputs


def run(job,index,source,base_receipt,out):
    manifest,_,_,sample,_=staged_inputs(job,index,source)
    ref=Reference.__new__(Reference);ref.index=sample
    record=json.loads((job/'motion/mr130/00000.json').read_bytes())
    depth,_=measured(job/'motion',0,record)
    base=json.loads(base_receipt.read_bytes())
    # The extracted estimated pose receipt is bound to the saved motion log.
    from .r08_capture import digest
    assert base['source_sha256']==digest(job/'motion/motion.json')
    estimate=base['estimates']
    state=NavigationState(estimate[0]['pose'])
    last_t=estimate[0]['t']
    for row in estimate[1:]:
        if row['t']>record['t']+1e-6:break
        pose=np.asarray(row['pose']);d=pose-state.raw.pose
        state.update(np.r_[rotation2(state.raw.pose[2]).T@d[:2],np.arctan2(np.sin(d[2]),np.cos(d[2]))])
        last_t=row['t']
    assert abs(last_t-record['t'])<1e-5
    raw=state.raw.pose.copy();prior=np.asarray(record['prior'])
    before=state.corrected.pose.copy(); covariance=state.corrected.base_covariance().copy()

    # No physics or acquisition: the test adapter returns the existing native
    # image and existing ray ledger. It is excluded from the live runner.
    class ArchiveExposure:
        def full(self):
            keys=('valid','receiver_in_range','ray_engine','ray_device','ray_count','backend')
            return depth,{k:record[k] for k in keys if k in record}

    out.mkdir();sensor=MR130.__new__(MR130);sensor.out=out;sensor.files=out/'mr130';sensor.files.mkdir()
    sensor.closed=None;sensor.last=-np.inf;sensor.frames=[];sensor.total=0
    sensor.reference=ref;sensor.eyes=np.array([s['xyz'] for s in manifest['stations']]);sensor.margin=manifest['acquisition']['fixture_margin_m']
    sensor.camera=ArchiveExposure()
    result=sensor.capture_covariance(record['t'],prior,registrar=state,base_pose=raw)
    assert result['depth_sha256']==record['depth_sha256'] and result['stable_pixels']==record['stable_pixels']
    assert state.anchor_count==0 and state.last_capture_t is None and state.previous is None
    np.testing.assert_array_equal(state.raw.pose,raw)
    np.testing.assert_array_equal(state.corrected.pose,before)
    np.testing.assert_array_equal(state.corrected.base_covariance(),covariance)
    assert result['accepted'],result['reason']
    assert state.consume(record['t'],result,prior,sensor.last_world_xyz)
    assert state.anchor_count==1
    np.testing.assert_array_equal(state.corrected.pose,result['updated_base_estimate'])
    np.testing.assert_allclose(state.corrected.base_covariance(),result['updated_base_covariance'])
    try:state.consume(record['t'],result,prior,sensor.last_world_xyz)
    except ValueError:pass
    else:raise AssertionError('duplicate anchor accepted')
    report=dict(scope='Host-only actual R11 depth replay, no new sensor exposure or coverage score',
                original_frame=0,depth_sha256=result['depth_sha256'],stable_count=result['stable_pixels'],
                points=result['points'],xyz_sha256=hashlib.sha256(sensor.last_world_xyz).hexdigest(),
                held_p90_mm=result['held_p90_mm'],anchor_count=state.anchor_count,
                mode=result['registration_mode'],raw_remained_unchanged=bool(np.array_equal(state.raw.pose,raw)),
                duplicate_refused=True,corrected_covariance=state.corrected.base_covariance().tolist())
    with (out/'host-integration.json').open('x',encoding='utf8') as f:json.dump(report,f,indent=2)
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('job','index','source','base_receipt','out'):p.add_argument(k,type=Path)
    a=p.parse_args();run(a.job,a.index,a.source,a.base_receipt,a.out)
