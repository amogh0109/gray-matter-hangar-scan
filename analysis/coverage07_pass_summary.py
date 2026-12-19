"""Final offline consistency audit. Reads sealed measurement receipts and evaluation ledgers."""
from pathlib import Path
import json
import sys
import numpy as np
from coverage07_pass_eval import initial_state,check,sha,read_json,tally,IDS


def finish(root,work,dest):
    hit,merged,base=initial_state()
    control=(hit.flags,merged)
    with np.load(work/'refit.npz') as masks:
        refit=(masks['fixed'],masks['merged'])
    stats={}
    pairs=[]
    for mode,prior in [('original',control),('calibrated',refit)]:
        folder=work/mode
        record=folder/'pass-to-S17.json'
        meta=read_json(record)
        entries=meta['exposures']
        check([r['station'] for r in entries]==IDS,'missing or duplicated station')
        check(base['sample_sha256']==meta['sample_sha256'] and base['area_m2']==meta['area_m2'],'changed sample set')
        check(tally(prior[0])==meta['fixed'] and tally(prior[1])==meta['merged'],'wrong starting state')
        total=0
        for j,row in enumerate(entries):
            sid=IDS[j]
            station=root/f'repeat{sid:02}'
            check(sha(station/'repeat.json')==row['seal_sha256'],'repeat receipt changed')
            archived=read_json(folder/f'pass-to-S{sid:02}.json')
            check(archived['exposures']==entries[:j+1],'changed checkpoint')
            if mode=='calibrated':
                check(row['fit']==read_json(station/'fit.json'),'fit changed')
            else:
                check(row['xyz_sha256']==row['scored_sha256'],'unaltered XYZ mismatch')
            total+=row['retained']
            check(total==row['total_added'],'retention')
        pairs.append([(e['station'],e['seal_sha256'],e['xyz_sha256'],e['retained']) for e in entries])
        masks=folder/'union-hitsets.npz'
        with np.load(masks) as z:
            post=z['fixed'],z['merged']
        check(np.array_equal(np.maximum(post[0],prior[1]),post[1]),'merged repeat union')
        report=dict(receipt_sha256=sha(record),mask_sha256=sha(masks),
                    eval_s=sum(e['eval_s'] for e in entries),final={})
        for role,before,after in zip(('fixed','merged'),prior,post):
            check(np.all(after>=before) and tally(after)==entries[-1][role+'_union'],'union hits')
            report['final'][role]=dict(before=tally(before),after=tally(after),
                added={key:value-tally(before)[key] for key,value in tally(after).items()})
        stats[mode]=report
    check(pairs[0]==pairs[1],'passes differ')
    models=[r['fit'] for r in entries]
    results=dict(run=base['baseline'],sample_sha256=base['sample_sha256'],seed=42,n=base['n'],
                 mesh_area_m2=base['area_m2'],rays=sum(r['rays'] for r in entries),
                 repeat_points=total,combined_fixed=698731121+total,combined_merged=702246350+total,
                 approved_fits=sum(m['accepted'] for m in models),holdout=sum(m['holdout'] for m in models),
                 capture_s=sum(e['capture_s'] for e in entries),comparisons=stats)
    for name in ['before','after']:
        results['station_median_abs_residual_mm_'+name]=np.median(
            [m['holdout_abs_mm_'+name] for m in models],axis=0).tolist()
    results['evidence_bytes']=sum(f.stat().st_size for sid in IDS
                                  for f in (root/f'repeat{sid:02}').rglob('*') if f.is_file())
    with dest.open('x') as f:
        json.dump(results,f,indent=2)
    print(json.dumps(results,indent=2))


if __name__=='__main__':
    finish(*map(Path,sys.argv[1:]))
