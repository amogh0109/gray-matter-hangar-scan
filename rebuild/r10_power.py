"""Per-head stationary scanner energy ledger for R10.

The installed internal pair is the default. External products are enabled only
by a complete versioned hardware evidence profile; no external capacity or
charging duration is assumed here.
"""
import json
from pathlib import Path
import math
from .r08_capture import IDS,require,digest


def stock():
    return dict(model='Leica P40 internal GEB242 pair',capacity_wh=171.68,
                peak_w=95.,catalogue_runtime_s=19800.,charge_s=None,
                charger_pair_allowance_s=14400.,charge_credit_wh=0,
                source='research/industrial/p40-safety-2026-12-17/p40-energy.json',
                configured=False,physical_dispatch=False)


def profile(path=None):
    if path is None:
        return stock()
    path=Path(path).resolve(strict=True)
    cfg=json.loads(path.read_bytes())
    if cfg.get('schema')=='gray-matter.research.p40-extended-power.v1':
        candidate=cfg['external_battery_candidate']
        scanner=cfg['scanner']
        require(candidate['model']=='GEB271' and candidate['article']==766783 and
                scanner['model']=='Leica ScanStation P40','Unexpected sourced power hardware')
        # Conservative accounting includes only the external nominal rating.
        # Simultaneous attachment does not establish usable discharge order.
        return dict(model='Leica GEB271',capacity_wh=candidate['nominal_nameplate_lower_source_wh'],
                    peak_w=scanner['max_w'],catalogue_runtime_s=candidate['manufacturer_external_typical_continuous_runtime_s'],
                    charge_s=candidate['manufacturer_external_typical_full_charge_s'],
                    charge_time_basis='Manufacturer typical, actual delivery and SOC unverified',
                    source_sha256=digest(path),source=str(path),configured=True,
                    verified_for_simulation=False,physical_dispatch=False,charge_credit_wh=0,
                    guaranteed_usable_wh=candidate.get('guaranteed_usable_wh'),
                    limitations=['External-only nominal budget, no assumed internal switchover',
                                 'Assembly geometry/placement and power delivery not verified'])
    # The hardware team must identify the exact stock combination, capacity,
    # full-charge schedule, permitted external supply behavior, cable and
    # support. Until such a record exists, the internal default persists.
    require(cfg.get('verified_for_simulation') is True and cfg.get('model')=='Leica GEB271'
            and all(cfg.get(k) for k in ('manufacturer_source','procurement_source','assembly_source',
                                       'charger_model','energy_basis','charge_time_basis','cable_model',
                                       'mount_model','output_behavior')),
            'External stationary battery evidence incomplete')
    for k in ('capacity_wh','peak_w','catalogue_runtime_s','charge_s'):
        require(isinstance(cfg.get(k),(float,int)) and math.isfinite(cfg[k]) and cfg[k]>0,
                f'External battery missing sourced {k}')
    return dict(cfg,source_sha256=digest(path),charge_credit_wh=0,
                configured=True,physical_dispatch=False)


def begin(surveys,config):
    require(surveys in (1,2),'Expected one or two complete surveys')
    seconds=3246.*surveys
    if config.get('mode')=='r11-powered':
        startup=config['startup_s']
        total=seconds+startup
        require(total<=min(config['capacity_wh']*3600/config['operating_w'],config['catalogue_runtime_s']),
                'Powered survey budget including startup exceeds available capacity')
        phases=[dict(kind='startup',duration_s=startup,head_active_seconds={str(s):0. for s in IDS})]
        phases.extend(dict(kind='native survey',duration_s=3246.,head_active_seconds={str(s):3246. for s in IDS})
                      for _ in range(surveys))
        seconds={str(s):total for s in IDS}
        return dict(profile=config,head_seconds=seconds,phases=phases,
                    elapsed_s=total,energy_scenarios=energy_scenarios(config,seconds),
                    schedule='All heads powered until fixed phase finishes; no charge or pack swap')
    return dict(profile=config,head_seconds={str(s):seconds for s in IDS},schedule='No assumed recharge or pack swap')


def remaining(ledger,sid):
    c=ledger['profile']
    cap=min(c['capacity_wh']*3600/c.get('operating_w',c['peak_w']),c['catalogue_runtime_s'])
    return max(0.,cap-ledger['head_seconds'][str(sid)])


def energy_scenarios(config,seconds):
    result={}
    for name,power in (('nominal',config['typical_w']),('maximum',config['peak_w'])):
        used={sid:t*power/3600 for sid,t in seconds.items()}
        left={sid:config['capacity_wh']-wh for sid,wh in used.items()}
        result[name]=dict(power_w=power,used_wh=used,remaining_above_reserve_wh=left,
            within_model_budget=all(wh>=-1e-9 for wh in left.values()) and
                max(seconds.values())<=config['catalogue_runtime_s'])
    return result


def stage_seconds(config,coarse_s,window_s,count):
    if config.get('mode')=='r11-powered':
        return config['stage_overhead_s']+config['timing_factor']*(coarse_s+count*window_s)
    return coarse_s+count*window_s


def window_allowance(ledger,sid,coarse_s,window_s):
    c=ledger['profile']
    scale=c.get('timing_factor',1.)
    before=c.get('stage_overhead_s',0.)+scale*coarse_s
    return max(0,math.floor((remaining(ledger,sid)-before)/(scale*window_s)))


def powered_idle(ledger,elapsed_s):
    """Debit observed host planning delay while every R11 fixed head waits powered."""
    c=ledger['profile']
    require(c.get('mode')=='r11-powered' and math.isfinite(elapsed_s) and elapsed_s>=0,
            'Invalid powered idle interval')
    charged=min(elapsed_s,min(remaining(ledger,sid) for sid in IDS))
    seconds={sid:t+charged for sid,t in ledger['head_seconds'].items()}
    phase=dict(kind='measured host planning idle',duration_s=charged,host_wall_s=elapsed_s,
        head_active_seconds={str(s):0. for s in IDS},head_idle_seconds={str(s):charged for s in IDS})
    return dict(ledger,head_seconds=seconds,elapsed_s=ledger['elapsed_s']+charged,
        phases=[*ledger['phases'],phase],energy_scenarios=energy_scenarios(c,seconds),
        head_energy_wh={sid:t*c['operating_w']/3600 for sid,t in seconds.items()})


def debit(ledger,windows,coarse_s,window_s,*,coarse_heads=None):
    by_head={}
    for w in windows:
        by_head[w['sid']]=by_head.get(w['sid'],0)+1
    seconds=dict(ledger['head_seconds'])
    c=ledger['profile']
    if c.get('mode')=='r11-powered':
        heads=set(coarse_heads if coarse_heads is not None else by_head)
        require(heads and set(by_head).issubset(heads) and heads.issubset(IDS),'No valid powered stage coarse heads')
        window_times={sid:0. for sid in heads}
        for w in windows:
            window_times[w['sid']]+=window_s*w.get('window_cells',1790**2)/(1790**2)
        activity={str(s):c['timing_factor']*(coarse_s+window_times[s]) if s in heads else 0. for s in IDS}
        duration=c['stage_overhead_s']+max(activity.values())
        for sid in IDS:
            require(duration<=remaining(ledger,sid)+1e-8,'Powered simultaneous fixed stage exceeds reserve')
            seconds[str(sid)]+=duration
        phase=dict(kind='adaptive stage',duration_s=duration,head_active_seconds=activity,
            head_idle_seconds={str(s):duration-activity[str(s)] for s in IDS})
        return dict(ledger,head_seconds=seconds,elapsed_s=ledger['elapsed_s']+duration,
            phases=[*ledger['phases'],phase],energy_scenarios=energy_scenarios(c,seconds),
            head_energy_wh={sid:t*c['operating_w']/3600 for sid,t in seconds.items()})
    for sid,count in by_head.items():
        duration=coarse_s+count*window_s
        require(duration<=remaining(ledger,sid)+1e-8,'Scanner peak-bound power reserve exhausted')
        seconds[str(sid)]+=duration
    return dict(ledger,head_seconds=seconds,
                head_energy_wh={sid:t*ledger['profile']['peak_w']/3600 for sid,t in seconds.items()})
