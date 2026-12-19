"""Stream R11 sealed motion metadata; never load true trace or object/score data."""
from collections import Counter
import json
from pathlib import Path
import re

import numpy as np

from rebuild.r12_mobile_recovery import RecoveryBudget


ROOT=Path('E:/GrayMatter-runs/r11-da6d226372705d7a381b')
OUT=Path('F:/GrayMatter-runs/mobile-energy/r11-rejection-audit-v2.json')


def motion_arrays(path):
    fields={k:[] for k in ('replans','observations','active_localization','strips','events')}
    active=None; block=[]
    with path.open(encoding='utf8') as f:
        for line in f:
            if line.startswith('  "'):
                match=re.match(r'  "([^"\n]+)": \[',line)
                active=match[1] if match and match[1] in fields else None
                block=[]
            elif active and line.startswith('    {'):
                block=[line]
            elif active and block:
                block.append(line)
                if line.startswith('    }'):
                    fields[active].append(json.loads(''.join(block).rstrip().rstrip(',')))
                    block=[]
    return fields


def main():
    frames=[json.loads(p.read_bytes()) for p in sorted((ROOT/'motion/mr130').glob('*.json'))]
    m=motion_arrays(ROOT/'motion/motion.json')
    obs=m['observations']; active=m['active_localization']; replans=m['replans']
    assert len(frames)==len(obs)==len(active)
    assert all(abs(f['t']-o['t'])<1e-6 and bool(f['accepted'])==bool(o['accepted']) for f,o in zip(frames,obs))
    last=max(i for i,f in enumerate(frames) if f['accepted']); tail=frames[last+1:]
    by_reason=Counter(f['reason'] for f in frames)
    # R11 logs one feedback entry per resolution; pre-capture failures have
    # zero cells and the same plan/row but no native frame. Join by ordering.
    capture_reasons=set(f['reason'] for f in frames)|{'accepted depth'}
    feedback=[r for r in replans if 'new_wrist_voxels' in r]
    captured=[r for r in feedback if r['reason'] in capture_reasons]
    assert len(captured)==len(frames)
    assert all(c['row']==o['row'] for c,o in zip(captured,obs))
    # Counterfactual replay of observed outcomes only; recovery choices and
    # alternative trajectories would differ, so no alternative success claim.
    p=RecoveryBudget()
    stop=None; i=0
    for f in feedback:
        if f['reason'] in capture_reasons:
            x=frames[i]; a=active[i]
            if a['localization_view'] and p.recovery_needed() and p.recoveries<p.max_recoveries:
                p.recoveries+=1
            row=p.outcome(capture=True,accepted=x['accepted'],novel=bool(f['confirmed'] or f['new_wrist_voxels']),
                          weak=a['weak'],recovery=a['localization_view'],reason=x['reason'])
            i+=1
        else:
            row=p.outcome(capture=False,accepted=False,novel=False,weak=True,reason=f['reason'])
        if row['stop'] and stop is None:
            stop=dict(frame_count=i,row=row)
    # Isolate actual accumulated failure burst and cap-only effect independent
    # of earlier counterfactual changes.
    tail_budget=RecoveryBudget(); tail_stop=None
    for i in range(last+1,len(frames)):
        f,a=frames[i],active[i]
        if a['localization_view'] and tail_budget.recovery_needed() and tail_budget.recoveries<tail_budget.max_recoveries:
            tail_budget.recoveries+=1
        r=tail_budget.outcome(capture=True,accepted=False,novel=False,weak=True,recovery=a['localization_view'],reason=f['reason'])
        if r['stop']:
            tail_stop=dict(frame=i,t=f['t'],stop=r['stop']);break
    pred=[float(np.linalg.norm(np.array(f['prediction'])[:3,3]-np.array(f['prior'])[:3,3])) for f in tail if 'prediction' in f]
    tailobs=obs[last+1:]
    recovery=Counter('localization' if r['localization_view'] else 'ordinary' for r in active[last+1:])
    strip_ids={o['strip_id'] for o in tailobs}
    result=dict(frames=len(frames),accepted=sum(f['accepted'] for f in frames),frame_reasons=dict(by_reason),
                last_accepted=last,last_accepted_t=frames[last]['t'],end_frame_t=frames[-1]['t'],
                consecutive_rejects=len(tail),tail_reasons=dict(Counter(f['reason'] for f in tail)),
                tail_positive_valid_frames=sum(f['valid']>0 for f in tail),tail_anchor_counts=sorted(set(f['anchor_count'] for f in tail)),
                tail_raw_sigma_t_first_last=[tail[0]['uncertainty_m'],tail[-1]['uncertainty_m']],
                tail_raw_sigma_r_first_last=[tail[0]['uncertainty_rad'],tail[-1]['uncertainty_rad']],
                tail_corrected_vs_raw_optical_translation_m=[min(pred),float(np.median(pred)),max(pred)],
                tail_unique_rows=len({o['row'] for o in tailobs}),tail_strips=len(strip_ids),tail_view_types=dict(recovery),
                tail_confirmed=sum(o['verified_bins'] for o in tailobs),tail_points=sum(o['points'] for o in tailobs),
                feedback_reasons=dict(Counter(r['reason'] for r in feedback)),
                pre_capture_failures=len(feedback)-len(captured),events=len(m['events']),
                counterfactual_first_budget_stop=stop,tail_budget_stop=tail_stop)
    with OUT.open('x',encoding='utf8') as out:
        json.dump(result,out,indent=2)
    print(json.dumps(result,indent=2))


if __name__=='__main__':
    main()
