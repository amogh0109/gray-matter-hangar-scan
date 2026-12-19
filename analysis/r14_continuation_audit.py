"""Independent incremental R14 assessment from the sealed R13 threshold masks."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import numpy as np

from . import stream_eval as se
from .r13_continuation_audit import add_wrist, read


def audit(job, prior, reference):
    manifest=read(job/'continuation-manifest.json')
    previous=read(prior/'continuation-assessment.json')
    history=Path(__file__).parent/'history'
    receipt=history/previous['independent_receipt']
    old=read(receipt)
    check=se.check
    check(se.sha(receipt)==previous['independent_receipt_sha256'] and
          old['merged']==previous['merged'] and se.sha(reference)==old['reference_sha256'],
          'Changed previous independent evaluation')
    prev_manifest=read(prior/'continuation-manifest.json')
    check(se.sha(prior/'continuation-manifest.json')==old['continuation_manifest_sha256'] and
          manifest['fixed_manifest_sha256']==prev_manifest['fixed_manifest_sha256']==
          se.sha(job/'fixed/run.json')==se.sha(prior/'fixed/run.json') and
          manifest['prior_sources'][:-1]==prev_manifest['prior_sources'] and
          Path(manifest['prior_sources'][-1]['job'])==prior.resolve() and
          manifest['prior_sources'][-1]['mobile_sha256']==old['new_mobile_sha256'] and
          manifest['prior_sources'][-1]['fusion_sha256']==old['new_fusion_sha256'],
          'Changed staged measurement lineage')
    with np.load(prior/'offline-assessment-hitset.npz',allow_pickle=False) as z:
        bits=z['bits'];binding=json.loads(str(z['metadata']))
    check(binding['assessment_sha256']==se.sha(receipt) and
          binding['mask_sha256']==hashlib.sha256(bits).hexdigest() and
          binding['thresholds_mm']==list(se.RADII) and binding['samples']==se.SAMPLES,
          'Changed exact cached threshold masks')
    masks=np.unpackbits(bits,axis=1,count=se.SAMPLES).astype(bool)
    check(not np.any(masks[0]&~masks[1]),'Invalid nested thresholds')
    score=se.Score(reference,workers=1)
    sample=hashlib.sha256(score.surface).hexdigest()
    check(sample==old['sample_sha256']==binding['sample_sha256'],'Changed exact reference sample sequence')
    score.best[masks[1]]=.100
    score.best[masks[0]]=.003
    points=old['merged']['points'];score.total=points['total'];score.accepted=points['accepted']
    score.sum_sq=(points['rms_point_to_mesh_mm']/1000.)**2*score.accepted
    check(score.summary()['coverage']==old['merged']['coverage'],'Prior threshold mask counts changed')
    current=dict(fusion_sha256=manifest['new_fusion_sha256'],mobile_sha256=manifest['new_mobile_sha256'],
                 points=manifest['new_mobile_points'])
    add_wrist(score,job,current)
    final=score.summary()
    check(score.total==manifest['union_points'],'New combined registered count mismatch')
    result=dict(scope='Staged independent union: R11 fixed + R11/R12/R13/R14 accepted wrist; separate calibrated launches',
                fixed=old['fixed'],prior=old['merged'],merged=final,sample_sha256=sample,
                reference_sha256=se.sha(reference),prior_receipt_sha256=se.sha(receipt),
                new_fusion_sha256=current['fusion_sha256'],new_mobile_sha256=current['mobile_sha256'],
                marginal_percentage_points={k:(final['coverage'][k]['hits']-old['merged']['coverage'][k]['hits'])/10000
                                            for k in final['coverage']},
                continuation_manifest_sha256=se.sha(job/'continuation-manifest.json'),
                run=str(job.resolve()),time=datetime.now().astimezone().isoformat())
    target=history/(datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'-r14-continuation.json')
    with target.open('x',encoding='utf8') as out:json.dump(result,out,indent=2,allow_nan=False)
    with (job/'continuation-assessment.json').open('x',encoding='utf8') as out:
        json.dump(dict(result,independent_receipt=target.name,independent_receipt_sha256=se.sha(target)),out,
                  indent=2,allow_nan=False)
    print(target,json.dumps(result,indent=2),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('job','prior','reference'):p.add_argument(key,type=Path)
    a=p.parse_args();audit(a.job,a.prior,a.reference)
