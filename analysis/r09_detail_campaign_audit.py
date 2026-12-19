"""Offline full-object campaign audit with both- and first-pass baseline unions."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from .r08_audit import score_instance,check,sha,read,REF,se
from .r09_detail_audit import detail
from .r09_detail_stage_audit import disjoint


def baseline_data(cache,fixed,old):
    data=[]
    for seq,receipt in enumerate(old['verified']):
        file=cache/f'pass{seq}.npz'
        check(sha(file)==receipt['cache_sha256'] and
              sha(fixed.parent/f'pass{seq}'/'fixed-stage.json')==receipt['sha'],'Changed cached fixed baseline')
        with np.load(file,allow_pickle=False) as z:
            meta=json.loads(str(z['metadata']))
            bits=z['bits']
        check(meta['bits_sha256']==receipt['bits_sha256']==hashlib.sha256(bits).hexdigest(),'Changed hitset')
        data.append((meta,bits))
    return data


def union_summary(s,baselines):
    """No second point-to-mesh evaluation. Union exact independently verified hit sets."""
    best=s.best.copy()
    previous=(s.total,s.accepted,s.sum_sq)
    for meta,bits in baselines:
        for radius,b in zip(se.RADII,bits):
            hit=np.unpackbits(b).astype(bool)
            s.best[hit]=np.minimum(s.best[hit],radius/1000)
        s.total+=meta['total']
        s.accepted+=meta['accepted']
        s.sum_sq+=meta['ss']
    result=s.summary()
    s.best[:]=best
    s.total,s.accepted,s.sum_sq=previous
    return result


def same(a,b):
    check(all(a['coverage'][k]['hits']==b['coverage'][k]['hits'] for k in a['coverage']) and
          all(a['points'][k]==b['points'][k] for k in ('total','accepted','dropped')),'Prior union differs')
    np.testing.assert_allclose(a['points']['rms_point_to_mesh_mm'],b['points']['rms_point_to_mesh_mm'],atol=1e-9)


def run(out,initial,stages,cache,fixed,baseline,previous):
    tick=time.monotonic()
    roots=[initial,*stages,out]
    s=score_instance()
    bases=baseline_data(cache,fixed,baseline)
    same(union_summary(s,bases),baseline['fixed'])
    one_fixed=union_summary(s,bases[:1])
    all_rows=[]
    manifests=[]
    combined_before=None
    ss=0.
    for root in roots:
        record=read(root/'result.json')
        plan=read(root/'plan.json')
        hash_result=sha(root/'result.json')
        check(record['source_sha256']==sha(REF) and record['baseline_sha256']==baseline['run_sha256']==sha(fixed/'run.json')
              and record['engine']=='mujoco_warp.rays' and record['plan_sha256']==sha(root/'plan.json'),
              'Changed campaign source or plan')
        for name,h in record['sha256'].items():
            check(sha(root/name)==h,'Corrupted sealed measurement')
        seats=read(root/'physics-seating.json')
        check(seats['verified'] and not seats['collisions'],'Physical fixture failure')
        if root==out:
            check(record['campaign_sha256']==manifests,'Prior campaign digest chain')
            combined_before=union_summary(s,bases)
            same(combined_before,previous['combined'])
            ss=s.sum_sq
            counts_before=(s.total,s.accepted)
            check(len(record['points'])<=len(plan['windows']) and
                  (record['status']=='bounded lease stop' or len(record['points'])==len(plan['windows'])),
                  'Unexplained partial stage')
        for i,row in enumerate(record['points']):
            if root==initial and row['branch']!='target':
                continue
            if root==out:
                choice=plan['windows'][i]
                check(row['window_id']==i and row['id']==choice['sid'] and row['window']==choice['window'] and
                      row['rays']==choice.get('window_cells',plan['window_cells']) and
                      row['reobserve']==choice['reobserve'],'Unexpected campaign window')
                overlap=[r for r in all_rows if r['id']==row['id'] and not disjoint(r['window'],row['window'])]
                check(len(overlap)==choice['previous_overlap_count'] and
                      all(r['noise_sequence']!=row['noise_sequence'] for r in overlap),
                      'Duplicate native measurement stream')
            if row.get('calibration_source')=='prior':
                nav=initial
            elif row.get('calibration_source')=='campaign':
                nav=Path(row['calibration_root']).resolve()
                check(nav in [p.resolve() for p in roots[:-1]],'Untrusted calibration root')
            else:
                nav=root
            detail(root,row,s,nav)
            all_rows.append(row)
            print(root.name,row['branch'],row['points'],flush=True)
        manifests.append(hash_result)
    combined=union_summary(s,bases)
    one=union_summary(s,bases[:1])
    new_total=s.total-counts_before[0]
    new_accepted=s.accepted-counts_before[1]
    return dict(fixed=baseline['fixed'],before=combined_before,combined=combined,
        first_pass_only=one_fixed,first_pass_plus_all_adaptive=one,
        first_pass_dependency='Counterfactual union. Window selection and prior calibration used the two fixed passes.',
        incremental_rays=sum(r['rays'] for r in record['points']),windows=len(record['points']),
        new_total=new_total,new_accepted=new_accepted,new_dropped=new_total-new_accepted,
        new_rms_mm=float(np.sqrt(max(0,s.sum_sq-ss)/new_accepted)*1000) if new_accepted else None,
        marginal_percentage_points={k:(v['hits']-combined_before['coverage'][k]['hits'])/10000
                                     for k,v in combined['coverage'].items()},
        total_gain_percentage_points={k:(v['hits']-baseline['fixed']['coverage'][k]['hits'])/10000
                                      for k,v in combined['coverage'].items()},
        stage_sha256=manifests[-1],campaign_sha256=manifests,wall_s=time.monotonic()-tick,
        sample_sha256=baseline['sample_sha256'],metric='Whole object, 1M identical seed-42 samples, >100mm excluded.')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('out','initial','cache','fixed','baseline','previous','output'):
        p.add_argument(name,type=Path)
    p.add_argument('--prior-stage',action='append',default=[],type=Path)
    a=p.parse_args()
    result=run(a.out,a.initial,a.prior_stage,a.cache,a.fixed,read(a.baseline),read(a.previous))
    with a.output.open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result,indent=2),flush=True)
