"""Independent exact R15 incremental whole-object assessment; no planning imports."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import numpy as np

from . import stream_eval as se
from .r13_continuation_audit import add_wrist, read


def audit(job,r14,r13,reference):
    history=Path(__file__).parent/'history';check=se.check
    m=read(job/'continuation-manifest.json')
    latest=read(r14/'continuation-assessment.json');before=read(r13/'continuation-assessment.json')
    latest_receipt=history/latest['independent_receipt'];before_receipt=history/before['independent_receipt']
    check(se.sha(latest_receipt)==latest['independent_receipt_sha256'] and
          se.sha(before_receipt)==before['independent_receipt_sha256']==latest['prior_receipt_sha256'] and
          read(latest_receipt)['merged']==latest['merged'] and read(before_receipt)['merged']==before['merged'],
          'Changed prior independent receipts')
    x14=read(r14/'continuation-manifest.json')
    check(se.sha(r14/'continuation-manifest.json')==latest['continuation_manifest_sha256'] and
          m['fixed_manifest_sha256']==x14['fixed_manifest_sha256']==se.sha(job/'fixed/run.json') and
          m['prior_sources'][:-1]==x14['prior_sources'] and
          Path(m['prior_sources'][-1]['job'])==r14.resolve() and
          m['prior_sources'][-1]['fusion_sha256']==latest['new_fusion_sha256'] and
          m['prior_sources'][-1]['mobile_sha256']==latest['new_mobile_sha256'] and
          se.sha(reference)==latest['reference_sha256']==before['reference_sha256'],
          'Changed staged union or reference')
    with np.load(r13/'offline-assessment-hitset.npz',allow_pickle=False) as z:
        bits=z['bits'];binding=json.loads(str(z['metadata']))
    check(binding['assessment_sha256']==se.sha(before_receipt) and
          binding['mask_sha256']==hashlib.sha256(bits).hexdigest() and
          binding['thresholds_mm']==list(se.RADII) and binding['samples']==se.SAMPLES,
          'Changed cached exact threshold masks')
    masks=np.unpackbits(bits,axis=1,count=se.SAMPLES).astype(bool)
    check(not np.any(masks[0]&~masks[1]),'Inconsistent cumulative masks')
    score=se.Score(reference,workers=1)
    sample=hashlib.sha256(score.surface).hexdigest()
    check(sample==before['sample_sha256']==latest['sample_sha256']==binding['sample_sha256'],
          'Changed native reference-sample sequence')
    score.best[masks[1]]=.100;score.best[masks[0]]=.003
    points=before['merged']['points'];score.total=points['total'];score.accepted=points['accepted']
    score.sum_sq=(points['rms_point_to_mesh_mm']/1000.)**2*score.accepted
    check(score.summary()['coverage']==before['merged']['coverage'],'Cached threshold count mismatch')
    add_wrist(score,r14,m['prior_sources'][-1])
    check(score.summary()['coverage']==latest['merged']['coverage'] and
          score.summary()['points']['total']==latest['merged']['points']['total'],'R14 replay mismatch')
    current=dict(fusion_sha256=m['new_fusion_sha256'],mobile_sha256=m['new_mobile_sha256'],
                 points=m['new_mobile_points'])
    add_wrist(score,job,current)
    final=score.summary();check(score.total==m['union_points'],'Changed union point count')
    result=dict(scope='Independent exact staged union R11 fixed and R11–R15 accepted wrist, separate calibrated launches',
        fixed=latest['fixed'],prior=latest['merged'],merged=final,sample_sha256=sample,
        reference_sha256=se.sha(reference),prior_receipt_sha256=se.sha(latest_receipt),
        new_fusion_sha256=current['fusion_sha256'],new_mobile_sha256=current['mobile_sha256'],
        marginal_percentage_points={k:(final['coverage'][k]['hits']-latest['merged']['coverage'][k]['hits'])/10000
                                    for k in final['coverage']},
        continuation_manifest_sha256=se.sha(job/'continuation-manifest.json'),
        run=str(job.resolve()),time=datetime.now().astimezone().isoformat())
    target=history/(datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'-r15-continuation.json')
    with target.open('x',encoding='utf8') as f:json.dump(result,f,indent=2,allow_nan=False)
    receipt=se.sha(target)
    with (job/'continuation-assessment.json').open('x',encoding='utf8') as f:
        json.dump(dict(result,independent_receipt=target.name,independent_receipt_sha256=receipt),f,indent=2,allow_nan=False)
    bits=np.stack([np.packbits(score.best<=r/1000) for r in se.RADII])
    binding=dict(scope='Offline assessment only',sample_sha256=sample,assessment_sha256=receipt,
                 mask_sha256=hashlib.sha256(bits).hexdigest(),thresholds_mm=list(se.RADII),samples=se.SAMPLES)
    with (job/'offline-assessment-hitset.npz').open('xb') as f:np.savez(f,bits=bits,metadata=json.dumps(binding))
    print(target,json.dumps(result,indent=2),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('job','r14','r13','reference'):p.add_argument(key,type=Path)
    a=p.parse_args();audit(a.job,a.r14,a.r13,a.reference)
