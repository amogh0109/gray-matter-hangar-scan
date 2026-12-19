"""Independent exact whole-object union of R11, R12 and R13 retained measurements."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path

import numpy as np

from . import stream_eval as se
from rebuild.r09_store import Mobile,frame_bytes


def read(path):return json.loads(path.read_bytes())


def add_wrist(score,job,expected):
    fusion=read(job/'motion/fusion.json')
    se.check(se.sha(job/'motion/fusion.json')==expected['fusion_sha256'] and
             fusion['mobile_points']==expected['points'] and
             fusion['sha256']['mobile.ply']==expected['mobile_sha256'],'Changed wrist source identity')
    mobile=Mobile(job/'motion',fusion['frames'],fusion['mobile_points']);h=hashlib.sha256(mobile.header)
    count=0
    for i,frame in enumerate(fusion['frames']):
        se.check(frame['offset']==count and (not frame['points'] or frame['accepted']) and
                 frame['ray_engine']=='mujoco_warp.rays' and frame['ray_device']=='cuda:0','Invalid native wrist source')
        data=frame_bytes(job/'motion',i,frame);h.update(data)
        xyz=np.frombuffer(data,'<f4').reshape(-1,3);count+=len(xyz)
        for start in range(0,len(xyz),se.BLOCK):score.update(xyz[start:start+se.BLOCK])
        print(f'{job.name} native frame {i}: {count:,} registered rows verified',flush=True)
    se.check(count==expected['points'] and h.hexdigest()==expected['mobile_sha256'],'Changed logical mobile PLY')


def audit(job,prior,intermediate,surface_dir,reference):
    manifest=read(job/'continuation-manifest.json');old=read(prior/'assessment.json')
    middle=read(intermediate/'continuation-assessment.json');meta=read(surface_dir/'surface.json')
    old_summary=read(prior/'summary.json');history=Path(__file__).parent/'history'
    old_receipt=history/old['independent_receipt'];middle_receipt=history/middle['independent_receipt']
    sources=manifest['prior_sources'];check=se.check
    check(len(sources)==2 and [r['job'] for r in sources]==[str(prior.resolve()),str(intermediate.resolve())] and
          se.sha(old_receipt)==old['independent_receipt_sha256']==meta['assessment_receipt_sha256'] and
          se.sha(middle_receipt)==middle['independent_receipt_sha256'] and
          middle['prior_assessment_sha256']==old['independent_receipt_sha256'] and
          middle['prior_merged_sha256']==old['merged_sha256']==old_summary['merged_sha256']==meta['merged_sha256'] and
          manifest['fixed_manifest_sha256']==old_summary['fixed_sha256'] and
          all(se.sha(p/'fixed/run.json')==manifest['fixed_manifest_sha256'] for p in (prior,intermediate,job)) and
          sources[0]['fusion_sha256']==old_summary['fusion_sha256']==se.sha(prior/'motion/fusion.json') and
          sources[0]['mobile_sha256']==read(prior/'motion/fusion.json')['sha256']['mobile.ply'] and
          sources[1]['fusion_sha256']==middle['new_fusion_sha256'] and
          sources[1]['mobile_sha256']==middle['new_mobile_sha256'] and
          se.sha(reference)==old['reference_sha256']==middle['reference_sha256']==meta['reference_sha256'],
          'Changed staged evidence or earlier independent score')
    raw=(surface_dir/'surface.bin').read_bytes();check(hashlib.sha256(raw).hexdigest()==meta['sha256'],'Changed original exact hit classes')
    records=np.frombuffer(raw,dtype=[('xyz','<f4',3),('class','<u4')]);classes=records['class']
    score=se.Score(reference,workers=1)
    sample=hashlib.sha256(score.surface).hexdigest()
    check(sample==meta['sample_sha256']==old['sample_sha256']==middle['sample_sha256'] and
          np.array_equal(score.surface.astype('<f4'),records['xyz']) and len(classes)==se.SAMPLES and (classes<=2).all(),
          'Changed deterministic area reference samples')
    score.best[classes==0]=.003;score.best[classes==1]=.100
    points=old['merged']['points'];score.total=points['total'];score.accepted=points['accepted']
    score.sum_sq=(points['rms_point_to_mesh_mm']/1000.)**2*score.accepted
    check(score.summary()['coverage']==old['merged']['coverage'],'Original class count mismatch')
    add_wrist(score,intermediate,sources[1]);mid=score.summary()
    check(mid['coverage']==middle['merged']['coverage'] and mid['points']['total']==middle['merged']['points']['total'] and
          mid['points']['accepted']==middle['merged']['points']['accepted'],'R12 incremental reconstruction mismatch')
    current=dict(fusion_sha256=manifest['new_fusion_sha256'],mobile_sha256=manifest['new_mobile_sha256'],points=manifest['new_mobile_points'])
    add_wrist(score,job,current);final=score.summary()
    check(score.total==manifest['union_points'],'Changed final union total')
    result=dict(scope='Independent staged union: identical fixed, R11 accepted wrist, R12 accepted wrist, R13 accepted wrist; separate calibrated launches',
                run=str(job.resolve()),prior_r11=str(prior.resolve()),prior_r12=str(intermediate.resolve()),
                fixed=old['fixed'],r11=old['merged'],r12=mid,merged=final,
                marginal_percentage_points={k:(final['coverage'][k]['hits']-mid['coverage'][k]['hits'])/10000 for k in final['coverage']},
                sample_sha256=sample,reference_sha256=meta['reference_sha256'],
                prior_r11_assessment_sha256=se.sha(old_receipt),prior_r12_assessment_sha256=se.sha(middle_receipt),
                new_fusion_sha256=current['fusion_sha256'],new_mobile_sha256=current['mobile_sha256'],
                continuation_manifest_sha256=se.sha(job/'continuation-manifest.json'),time=datetime.now().astimezone().isoformat())
    target=history/(datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'-r13-continuation.json')
    with target.open('x',encoding='utf8') as out:json.dump(result,out,indent=2,allow_nan=False)
    receipt_hash=se.sha(target)
    with (job/'continuation-assessment.json').open('x',encoding='utf8') as out:
        json.dump(dict(result,independent_receipt=target.name,independent_receipt_sha256=receipt_hash),out,indent=2,allow_nan=False)
    # Save only the two packed audit masks and their binding for a future
    # independently verified incremental assessment; no planning use.
    masks=np.stack([np.packbits(score.best<=r/1000) for r in se.RADII])
    binding=dict(scope='Offline assessment only',sample_sha256=sample,assessment_sha256=receipt_hash,
                 mask_sha256=hashlib.sha256(masks).hexdigest(),thresholds_mm=list(se.RADII),samples=se.SAMPLES)
    with (job/'offline-assessment-hitset.npz').open('xb') as out:
        np.savez(out,bits=masks,metadata=json.dumps(binding))
    with (Path(__file__).parent.parent/'EXPERIMENTS.md').open('a',encoding='utf8') as out:
        out.write(f'\n\n### R13 staged continuation independent assessment\n\nWhole-object 3 mm {mid["coverage"]["3mm"]["percent"]:.4f}% to {final["coverage"]["3mm"]["percent"]:.4f}%, 100 mm {mid["coverage"]["100mm"]["percent"]:.4f}% to {final["coverage"]["100mm"]["percent"]:.4f}%. Same 1M seed-42 samples and verified native wrist receipts; exact cached threshold masks saved for future offline assessment only. [Receipt](analysis/history/{target.name}).\n')
    print(target,json.dumps(result,indent=2),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('job','prior','intermediate','surface_dir','reference'):p.add_argument(name,type=Path)
    a=p.parse_args();audit(a.job,a.prior,a.intermediate,a.surface_dir,a.reference)
