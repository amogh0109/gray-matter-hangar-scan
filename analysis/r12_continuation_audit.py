"""Independent paired whole-object audit of a staged R12 continuation."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path

import numpy as np

from . import stream_eval as se
from rebuild.r09_store import Mobile,frame_bytes


def read(path):return json.loads(path.read_bytes())


def audit(job,prior,surface_dir,reference):
    """Reuse only the independently hash-bound prior hit classes, not planning data."""
    manifest=read(job/'continuation-manifest.json');fusion=read(job/'motion/fusion.json')
    old=read(prior/'assessment.json');old_summary=read(prior/'summary.json')
    old_fusion=read(prior/'motion/fusion.json');meta=read(surface_dir/'surface.json')
    require=se.check
    require(manifest['prior_job']==str(prior.resolve()) and
            se.sha(job/'fixed/run.json')==manifest['fixed_manifest_sha256']==old_summary['fixed_sha256'] and
            se.sha(prior/'motion/fusion.json')==manifest['prior_fusion_sha256']==old_summary['fusion_sha256'] and
            old_fusion['sha256']['mobile.ply']==manifest['prior_mobile_sha256'] and
            se.sha(job/'motion/fusion.json')==manifest['new_fusion_sha256'] and
            fusion['sha256']['mobile.ply']==manifest['new_mobile_sha256'] and
            old['merged_sha256']==old_summary['merged_sha256']==meta['merged_sha256'] and
            old['independent_receipt_sha256']==meta['assessment_receipt_sha256'] and
            se.sha(reference)==old['reference_sha256']==meta['reference_sha256'],'Changed measured prior or continuation identity')
    receipt=Path(__file__).parent/'history'/old['independent_receipt']
    require(se.sha(receipt)==old['independent_receipt_sha256'],'Changed prior independent receipt')
    raw=(surface_dir/'surface.bin').read_bytes()
    require(hashlib.sha256(raw).hexdigest()==meta['sha256'],'Changed prior color hit classes')
    records=np.frombuffer(raw,dtype=[('xyz','<f4',3),('class','<u4')]);classes=records['class']
    score=se.Score(reference,workers=1)
    require(hashlib.sha256(score.surface).hexdigest()==meta['sample_sha256']==old['sample_sha256'] and
            np.array_equal(score.surface.astype('<f4'),records['xyz']) and len(classes)==se.SAMPLES and
            (classes<=2).all(),'Changed deterministic whole-object sample order')
    # Prior hit classes are sufficient statistics for the two inclusive
    # thresholds. Their exact old distances are unnecessary for a union.
    score.best[classes==0]=.003;score.best[classes==1]=.100
    points=old['merged']['points'];score.total=points['total'];score.accepted=points['accepted']
    score.sum_sq=(points['rms_point_to_mesh_mm']/1000.)**2*score.accepted
    require(score.summary()['coverage']==old['merged']['coverage'],'Prior classes differ from independent paired score')
    mobile=Mobile(job/'motion',fusion['frames'],fusion['mobile_points']);h=hashlib.sha256(mobile.header)
    count=0
    for i,frame in enumerate(fusion['frames']):
        require(frame['offset']==count and (not frame['points'] or frame['accepted']) and
                frame['ray_engine']=='mujoco_warp.rays' and frame['ray_device']=='cuda:0',
                'Invalid continuation native source')
        data=frame_bytes(job/'motion',i,frame);h.update(data)
        p=np.frombuffer(data,'<f4').reshape(-1,3);count+=len(p)
        for start in range(0,len(p),se.BLOCK):score.update(p[start:start+se.BLOCK])
        print(f'Independent continuation frame {i}: {count:,} registered rows',flush=True)
    require(count==manifest['new_mobile_points']==fusion['mobile_points'] and
            h.hexdigest()==manifest['new_mobile_sha256'] and score.total==manifest['union_points'],
            'Changed continuation logical mobile stream')
    union=score.summary();fixed=old['fixed'];before=old['merged']
    result=dict(scope='Independent staged same-layout fixed, original accepted wrist and new accepted wrist union; not uninterrupted resume',
                run=str(job.resolve()),prior=str(prior.resolve()),fixed=fixed,prior_merged=before,merged=union,
                marginal_percentage_points={k:(union['coverage'][k]['hits']-before['coverage'][k]['hits'])/10000 for k in union['coverage']},
                sample_sha256=meta['sample_sha256'],reference_sha256=meta['reference_sha256'],
                prior_assessment_sha256=se.sha(receipt),prior_merged_sha256=old['merged_sha256'],
                new_fusion_sha256=manifest['new_fusion_sha256'],new_mobile_sha256=h.hexdigest(),
                continuation_manifest_sha256=se.sha(job/'continuation-manifest.json'),time=datetime.now().astimezone().isoformat())
    history=Path(__file__).parent/'history'/(datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'-r12-continuation.json')
    with history.open('x',encoding='utf8') as out:json.dump(result,out,indent=2,allow_nan=False)
    with (job/'continuation-assessment.json').open('x',encoding='utf8') as out:
        json.dump(dict(result,independent_receipt=history.name,independent_receipt_sha256=se.sha(history)),out,indent=2,allow_nan=False)
    with (Path(__file__).parent.parent/'EXPERIMENTS.md').open('a',encoding='utf8') as out:
        out.write(f'\n\n### R12 staged continuation independent assessment\n\nWhole-object 3 mm prior {before["coverage"]["3mm"]["percent"]:.4f}% to union {union["coverage"]["3mm"]["percent"]:.4f}%, 100 mm prior {before["coverage"]["100mm"]["percent"]:.4f}% to union {union["coverage"]["100mm"]["percent"]:.4f}%. Matched 1M seed-42 samples, hash-verified actual new native wrist receipts and prior class/score binding. [Receipt](analysis/history/{history.name}).\n')
    print(history,json.dumps(result,indent=2),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('job','prior','surface_dir','reference'):p.add_argument(name,type=Path)
    a=p.parse_args();audit(a.job,a.prior,a.surface_dir,a.reference)
