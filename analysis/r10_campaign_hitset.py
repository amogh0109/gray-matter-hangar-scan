"""Isolated post-run union cache from an already scored measured campaign."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from .r08_audit import score_instance,check,sha,read,se
from .r09_detail_campaign_audit import baseline_data,union_summary,same
from .r09_detail_audit import detail


def rebuild_cache(fixed,cache,baseline,receipt,roots,output):
    s=score_instance()
    bases=baseline_data(cache,fixed,baseline)
    same(union_summary(s,bases),baseline['fixed'])
    check([sha(r/'result.json') for r in roots]==receipt['campaign_sha256'],'Campaign receipt chain changed')
    for i,root in enumerate(roots):
        record=read(root/'result.json')
        check(record['baseline_sha256']==baseline['run_sha256'] and
              record['plan_sha256']==sha(root/'plan.json'),'Campaign source changed')
        for row in record['points']:
            if i==0 and row['branch']!='target':
                continue
            if row.get('calibration_source')=='prior':
                nav=roots[0]
            elif row.get('calibration_source')=='campaign':
                nav=Path(row['calibration_root']).resolve()
                check(nav in [r.resolve() for r in roots[:i]],'Unknown calibration root')
            else:
                nav=root
            detail(root,row,s,nav)
        print(root.name,s.total,flush=True)
    combined=union_summary(s,bases)
    same(combined,receipt['combined'])
    bits=np.stack([np.packbits(s.best<=r/1000) for r in se.RADII])
    for _,base in bases:
        bits=np.bitwise_or(bits,base)
    hits=[int(np.unpackbits(b).sum()) for b in bits]
    check(hits==[combined['coverage'][f'{r}mm']['hits'] for r in se.RADII],'Wrong union bits')
    meta=dict(radii_mm=list(se.RADII),hits=hits,samples=1000000,seed=42,
              sample_sha256=baseline['sample_sha256'],campaign_sha256=receipt['campaign_sha256'],
              bits_sha256=hashlib.sha256(bits).hexdigest(),summary=combined)
    with output.open('xb') as f:
        np.savez_compressed(f,bits=bits,metadata=json.dumps(meta))
    print(json.dumps(dict(file=str(output),sha256=sha(output),**meta)),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('fixed','cache','baseline','receipt','output'):
        p.add_argument(name,type=Path)
    p.add_argument('roots',type=Path,nargs='+')
    a=p.parse_args()
    rebuild_cache(a.fixed,a.cache,read(a.baseline),read(a.receipt),a.roots,a.output)
