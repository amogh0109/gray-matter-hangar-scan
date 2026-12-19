"""Independent exact continuation from the last sealed R15 sample hitset."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import numpy as np

from . import stream_eval as se
from .r13_continuation_audit import add_wrist, read


def audit(job,prior,reference):
    history=Path(__file__).parent/'history'
    previous=read(prior/'continuation-assessment.json')
    receipt=history/previous['independent_receipt']
    old=read(receipt);m=read(job/'continuation-manifest.json')
    prev=read(prior/'continuation-manifest.json');check=se.check
    check(se.sha(receipt)==previous['independent_receipt_sha256'] and old['merged']==previous['merged'] and
          se.sha(reference)==old['reference_sha256'],'Changed prior evaluation')
    check(se.sha(prior/'continuation-manifest.json')==old['continuation_manifest_sha256'] and
          m['fixed_manifest_sha256']==prev['fixed_manifest_sha256']==se.sha(job/'fixed/run.json') and
          m['prior_sources'][:-1]==prev['prior_sources'] and Path(m['prior_sources'][-1]['job'])==prior.resolve() and
          m['prior_sources'][-1]['mobile_sha256']==old['new_mobile_sha256'] and
          m['prior_sources'][-1]['fusion_sha256']==old['new_fusion_sha256'],'Changed continuation lineage')
    with np.load(prior/'offline-assessment-hitset.npz',allow_pickle=False) as f:
        bits=f['bits'];b=json.loads(str(f['metadata']))
    check(b['assessment_sha256']==se.sha(receipt) and b['mask_sha256']==hashlib.sha256(bits).hexdigest() and
          b['thresholds_mm']==list(se.RADII) and b['samples']==se.SAMPLES,'Changed cached masks')
    masks=np.unpackbits(bits,axis=1,count=se.SAMPLES).astype(bool)
    check(not np.any(masks[0]&~masks[1]),'Invalid cumulative masks')
    score=se.Score(reference,workers=1);sample=hashlib.sha256(score.surface).hexdigest()
    check(sample==old['sample_sha256']==b['sample_sha256'],'Changed reference sample set')
    score.best[masks[1]]=.100;score.best[masks[0]]=.003
    pts=old['merged']['points'];score.total=pts['total'];score.accepted=pts['accepted']
    score.sum_sq=(pts['rms_point_to_mesh_mm']/1000.)**2*score.accepted
    check(score.summary()['coverage']==old['merged']['coverage'],'Prior hit counts changed')
    current=dict(fusion_sha256=m['new_fusion_sha256'],mobile_sha256=m['new_mobile_sha256'],points=m['new_mobile_points'])
    add_wrist(score,job,current);final=score.summary()
    check(score.total==m['union_points'],'Invalid new union point count')
    result=dict(scope='Independent staged whole-object union including all previous accepted measurements',
        fixed=old['fixed'],prior=old['merged'],merged=final,sample_sha256=sample,
        reference_sha256=se.sha(reference),prior_receipt_sha256=se.sha(receipt),
        new_fusion_sha256=current['fusion_sha256'],new_mobile_sha256=current['mobile_sha256'],
        marginal_percentage_points={k:(final['coverage'][k]['hits']-old['merged']['coverage'][k]['hits'])/10000
                                    for k in final['coverage']},
        continuation_manifest_sha256=se.sha(job/'continuation-manifest.json'),
        run=str(job.resolve()),time=datetime.now().astimezone().isoformat())
    path=history/(datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'-r15-next-continuation.json')
    with path.open('x',encoding='utf8') as f:json.dump(result,f,indent=2,allow_nan=False)
    sha=se.sha(path)
    with (job/'continuation-assessment.json').open('x',encoding='utf8') as f:
        json.dump(dict(result,independent_receipt=path.name,independent_receipt_sha256=sha),f,indent=2,allow_nan=False)
    bits=np.stack([np.packbits(score.best<=r/1000) for r in se.RADII])
    b=dict(scope='Offline assessment only',sample_sha256=sample,assessment_sha256=sha,
           mask_sha256=hashlib.sha256(bits).hexdigest(),thresholds_mm=list(se.RADII),samples=se.SAMPLES)
    with (job/'offline-assessment-hitset.npz').open('xb') as f:np.savez(f,bits=bits,metadata=json.dumps(b))
    print(path,json.dumps(result,indent=2),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('job','prior','reference'):p.add_argument(key,type=Path)
    a=p.parse_args();audit(a.job,a.prior,a.reference)
