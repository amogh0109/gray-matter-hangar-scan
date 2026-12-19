"""Rule 3 evidence report. Never read geometry, cloud data or scoring files."""
import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path

import numpy as np

from .energy_runtime import battery_trace, charge_update, plan_missions, reserve_check
from .energy_evidence import load_reviewed

CONFIG = Path(__file__).with_name('energy_config.json')
ROOT = CONFIG.parent.parent
IDS = [*range(1,10), *range(11,18)]


def trial_enabled():
    flag=os.environ.get('GRAYMATTER_SAFETY_TRIAL','0')
    if flag not in ('0','1'):
        raise ValueError('Invalid GRAYMATTER_SAFETY_TRIAL')
    if flag=='0' and 'GRAYMATTER_POWERED_DELAY_S' in os.environ:
        raise ValueError('Powered delay requires the Safety trial')
    return flag=='1'


def mission_budget(cfg,p40,delay_s,drive_s=0.,missions=1):
    """All-on single-mission scheduling bound. Never substitutes for usable charge."""
    if ((delay_s is not None and (type(delay_s) not in (int,float)
            or not math.isfinite(delay_s) or delay_s<0)) or type(drive_s) not in (int,float)
            or not math.isfinite(drive_s) or drive_s<0 or type(missions) is not int
            or not 1<=missions<=1000):
        raise ValueError('Invalid Safety trial duration')
    power=p40['power']
    scan=p40['timing']['scan_duration_s']
    rover=cfg['rover']['runtime_upper_s']
    typical=power['typical_runtime_s']
    peak=power['max_w']
    wh=power['capacity_wh']
    if not all(math.isfinite(v) and v>0 for v in (rover,scan,typical,peak,wh)):
        raise ValueError('Missing rating')
    ceiling=min(rover,typical,3600*wh/peak)
    before=scan+(delay_s or 0.)
    elapsed=(before+drive_s)*missions
    if not math.isfinite(elapsed):
        raise ValueError('Invalid elapsed mission window')
    allowance=max(0.,ceiling-before)
    ok=elapsed<=ceiling and allowance>=4.
    packs={}
    for i in IDS:
        packs[f'S{i:02d}']=dict(pair_nominal_wh=wh,typical_runtime_s=typical,
                time_debit_s=elapsed,remaining_typical_s=max(0.,typical-elapsed),
                max_power_w=peak,max_power_debit_wh=elapsed/3600*peak,
                remaining_nominal_at_max_w_wh=max(0.,wh-elapsed/3600*peak),
                charge_pair_allowance_s=p40['charger']['full_charge_schedule_s_by_pack_count']['2'],
                soc=None)
    packs['rover']=dict(runtime_upper_s=rover,time_debit_s=elapsed,
                        remaining_upper_s=max(0.,rover-elapsed),soc=None,actual_wh=None,
                        powered_accessories=[i for r in cfg['rail_devices'] for i in r['ids']])
    return dict(schema=1,policy='safety-all-powered-v1',known_powered_delay_s=delay_s,
                simultaneous_scan_s=scan,drive_s=drive_s,missions=missions,
                accounted_powered_s=elapsed,drive_limit_s=allowance,
                within_simulation_budget=ok,automatic_charge_credit_wh=0,
                rover_charge_verified=False,actuation_authorized=False,packs=packs,
                basis='Full rating assumed. All packs on through the schedule. P40 maximum power envelope. '
                      'Missing delay excluded, not measured. No SOC or automatic recharge.')


def trial_budget(delay_s,drive_s):
    return mission_budget(*_inputs(),delay_s,drive_s)


class UnsupportedProfile(ValueError):
    """The requested run has no applicable rating in this evidence set."""


class SafetyStop(ValueError):
    """A logged terminal collision or hold must remain replayable."""


def _read(path, expected=None):
    raw = path.read_bytes()
    if expected and hashlib.sha256(raw).hexdigest()!=expected:
        raise ValueError('Digest mismatch for '+path.name)
    return json.loads(raw)


def _inputs():
    cfg = _read(CONFIG)
    p40 = _read(ROOT/cfg['p40'])
    if (p40['station_ids']!=IDS or p40['article']!=827494
            or p40['power']['count']!=2 or p40['charger']['article']!=799187):
        raise ValueError('Unsupported P40 inventory')
    return cfg,p40


def measured_duty(times, transitions, samples, *, max_gap_s):
    """Integrate synchronized pack telemetry without inventing a per-mode load.

    Transition masks are ordered by interval. Require full, exact trace
    coverage. Positive charge flow while the rover is driving is unsupported.
    """
    t=np.asarray(times,dtype=float)
    if len(t)<2 or t[0]!=0 or not np.isfinite(t).all() or np.any(np.diff(t)<=0):
        raise ValueError('Invalid duty clock')
    stamps=np.asarray([s['t'] for s in samples],float)
    if not len(stamps) or stamps[0]!=0 or stamps[-1]!=t[-1]:
        raise ValueError('No synchronized BMS coverage')
    evidence=battery_trace(samples,now_s=float(t[-1]),max_gap_s=max_gap_s)
    if evidence['terminal_input_wh']>0 or any(s['power_supply_status']==1 for s in samples):
        raise ValueError('Unexpected charge during drive')
    watts=np.asarray([-s['current']*s['voltage'] for s in samples])
    # Split each piecewise-linear power interval at every odometry timestamp.
    knots=np.union1d(t,stamps)
    power=np.interp(knots,stamps,watts)
    energy=(power[:-1]+power[1:])*.5*np.diff(knots)/3600
    ix=np.searchsorted(t,knots[:-1],side='right')-1
    masks=np.asarray(list(transitions.values()),dtype=bool)
    if masks.shape!=(len(transitions),len(t)-1) or not np.all(masks.sum(0)==1):
        raise ValueError('Duty phases must partition every interval')
    phases={key:float(energy[mask[ix]].sum()) for key,mask in zip(transitions,masks)}
    if not math.isclose(sum(phases.values()),evidence['terminal_output_wh'],abs_tol=1e-9):
        raise ValueError('Battery accounting mismatch')
    return dict(terminal_output_wh=evidence['terminal_output_wh'],phase_wh=phases,
                sample_count=len(stamps),method='Synchronized terminal voltage x current, linear power interpolation')


def _trace(out, cfg, p40, rover_state):
    """Offline timing cross-check only. No qpos or true pose use for load classification."""
    summary = _read(out/'summary.json') if (out/'summary.json').exists() else {}
    run = _read(out/'run.json',summary.get('run_sha256'))
    mobile = _read(out/'mobile.json',summary.get('motion_sha256'))
    if any(x.get('mobile_profile')!=cfg['mobile_profile'] for x in (mobile,run)):
        raise UnsupportedProfile('Archived or unsupported mobile profile, Safety ratings not applied')
    if (run['profile']!='1/1' or run['installed_ids']!=IDS or run['model']!=p40['model']
            or run['acquisition']['sample_time_estimate_s']!=p40['timing']['scan_duration_s']):
        raise UnsupportedProfile('No matching full P40 schedule')
    if (mobile['mobile_hardware']['camera_article']!='82635D435FDK'
            or mobile['battery']['runtime_upper_s']!=cfg['rover']['runtime_upper_s']
            or summary.get('mobile_profile',cfg['mobile_profile'])!=cfg['mobile_profile']):
        raise ValueError('Inconsistent Safety profile, camera or runtime')
    pack=run['acquisition']['batteries']
    for k in ('battery','count','nominal_v','each_ah','charger'):
        if pack[k]!=p40['power'][k]:
            raise ValueError('Different P40 pack or charger')
    trace = mobile['sweep']['trace']
    file = out/'mobile-physics-motion.bin'
    with file.open('rb') as fp:
        digest=hashlib.file_digest(fp,'sha256').hexdigest()
    if (digest!=trace['sha256'] or summary.get('physics_sha256',digest)!=digest
            or trace['format']!='<9dB' or file.stat().st_size!=73*trace['rows']
            or mobile['sweep']['intervals']+1!=trace['rows']):
        raise ValueError('Invalid time trace')
    data=np.memmap(file,mode='r',dtype=[('time','<f8'),('unused','V64'),('result','u1')])
    if (data['time'][0]!=0 or data['result'][0]!=0 or
            not np.all(np.isin(data['result'][1:-1],(1,2))) or
            not np.allclose(np.diff(data['time']),.005,atol=1e-9,rtol=0)):
        raise ValueError('Incomplete or interrupted physics intervals')
    last=int(data['result'][-1])
    if ((last==3 and not mobile['collisions']) or (last==4 and not mobile['hull_stops'])
            or last>4 or (last==0 and len(data)>1)):
        raise ValueError('Inconsistent stop evidence')
    if mobile['collisions'] or mobile['hull_stops']:
        raise SafetyStop('Recorded contact or conservative hold. Incomplete mission, no repeat.')
    trajectory=mobile['trajectory']
    t=np.array([r['time'] for r in trajectory])
    pose=np.asarray([r['estimated'] for r in trajectory],float)
    dt=np.diff(t)
    if (len(dt)==0 or pose.shape!=(len(t),3) or not np.isfinite(pose).all() or not np.isfinite(t).all() or
            t[0]!=0 or not np.all(dt>0) or np.max(dt)>.100001 or
            abs(t[-1]-data['time'][-1])>1e-6 or t[-1]!=mobile['duration_s'] or
            not np.allclose(t,data['time'][np.rint(t/.005).astype(int)],atol=1e-6,rtol=0)):
        raise ValueError('Unaligned motion and odometry records')
    delta=np.diff(pose,axis=0)
    moves=np.any(delta[:,:2]!=0,axis=1)
    turn=(delta[:,2]!=0)&~moves
    idle=~moves & ~turn
    observed=dict(translating_s=round(float(dt[moves].sum()),6),
                  turn_only_s=round(float(dt[turn].sum()),6),
                  stationary_s=round(float(dt[idle].sum()),6))
    shots=[c for r in mobile['replans'] for c in r.get('captures',[])]
    if (mobile['sensing']['frames']!=len(dt) or len(shots)!=mobile['sensing']['camera_views'] or
            not np.isin([c['t'] for c in shots],t).all()):
        raise ValueError('Capture record mismatch')
    bms=None
    if 'duty_samples' in rover_state:
        bms=measured_duty(t,dict(translating=moves,turn_only=turn,stationary=idle),
                          rover_state['duty_samples'],max_gap_s=rover_state['max_gap_s'])
    trial={}
    if 'mission_budget' in mobile or 'motion_limits' in mobile:
        saved=mobile.get('mission_budget',{})
        if (not mobile.get('motion_limits') or run.get('layout')!='trial-p40-gst' or
                saved!=mission_budget(cfg,p40,saved.get('known_powered_delay_s'),float(t[-1]))):
            raise ValueError('Safety trial budget does not match receipt')
        trial['safety_trial']=True
        trial['motion_caps_met']=mobile['motion_limits'].get('operational_caps_met') is True
        trial['known_powered_delay_s']=saved['known_powered_delay_s']
    return dict(**observed,**trial,duration_s=float(t[-1]),odometry_samples=len(t),bms=bms,
                physics_intervals=len(data)-1,trace_sha256=digest,
                paired_lidar_ticks=mobile['sensing']['frames'],captures=len(shots),
                capture_modes=dict(Counter(c['acquisition'] for c in shots)),
                basis='Estimated odometry increments at 0.1 s. Stationary means no rounded change. '
                      'Exposure times are events within the trace, not extra acquisition intervals.')


def _report(cfg,p40,trace,initial,missions,commissioning=None):
    power=p40['power']
    charger=p40['charger']
    secs=p40['timing']['scan_duration_s']
    count=len(IDS)
    schedules=charger['full_charge_schedule_s_by_pack_count']
    nominal=round(power['nominal_v']*power['each_ah']*power['count'],6)
    typical=power['typical_w']*secs/3600
    peak=power['max_w']*secs/3600
    if not math.isclose(nominal,power['capacity_wh']) or not math.isclose(
            peak,p40['timing']['per_head_max_sweep_wh']):
        raise ValueError('Inconsistent fixed energy evidence')
    devices={}
    packs={}
    for station in IDS:
        name=f'S{station:02d}'
        packs[name]=dict(nominal_wh=nominal,charge_schedule_s=schedules['2'],minimum_budget_wh=peak,
                         runtime_exceeded=secs>power['typical_runtime_s'])
        devices[name]=dict(**packs[name],model=p40['model'],source=cfg['p40'],
            pack=power['battery'],pack_count=2,charger=power['charger'],
            typical_runtime_s=power['typical_runtime_s'],scan_s=secs,
            typical_scan_wh=typical,maximum_power_scan_wh=peak,
            idle_wh=None,overhead_wh=None,measured_wh=None,
            exact_charge_s=power['exact_charge_s'],swap_automated=False)
    rover=cfg['rover']
    duration=trace['duration_s'] if trace else None
    moving=trace['translating_s']+trace['turn_only_s'] if trace else None
    packs['rover']=dict(nominal_wh=rover['nominal_v']*rover['nominal_ah'],
                        charge_schedule_s=rover['charge_schedule_s'],
                        runtime_exceeded=duration is not None and duration>rover['runtime_upper_s'])
    devices['rover']=dict(**packs['rover'],model=rover['name'],source=rover['sheet'],
        pack=rover['pack'],runtime_upper_s=rover['runtime_upper_s'],drive_s=duration,
        moving_s=moving,stationary_s=trace['stationary_s'] if trace else None,
        moving_wh=None,stationary_wh=None,fixed_stage_idle_wh=None,measured_wh=None,
        actual_charge_s=None,report='Pack includes rails, motors, computer, router, safety PLC and losses.')
    if trace and trace.get('bms'):
        trace['bms']['provenance']='Unreviewed caller input. Diagnostic only.'
    matched=False
    if commissioning:
        # A commissioning test on the same duty is evidence of that test only.
        # Never attribute its energy to a historical simulated mission.
        matched=bool(trace and commissioning['duty_trace_sha256']==trace['trace_sha256']
                     and commissioning['duty_duration_s']==duration)
        loaded=commissioning['loaded']
        devices['rover'].update(commissioning=commissioning,
            actual_charge_s=commissioning['charge']['observed_charge_to_full_s'],
            observed_loaded_runtime_s=loaded['duration_s'],matched_duty=matched,
            matched_duty_wh=loaded['duty_wh'] if matched else None)
        if matched:
            packs['rover']['minimum_budget_wh']=loaded['duty_wh']
    for ref in cfg['rail_devices']:
        for key in ref['ids']:
            loads=ref['reference_loads_w']
            def compare(seconds):
                return {k:w*seconds/3600 for k,w in loads.items()} if trace else None
            devices[key]=dict(model=ref['model'],source=ref['source'],parent='rover',
                              independent_battery=False,rail=ref['rail'],basis=ref['basis'],
                              reference_loads_w=loads,measured_wh=None,
                              if_continuously_powered_moving_wh=compare(moving),
                              if_continuously_powered_stationary_wh=compare(
                                  trace['stationary_s'] if trace else None))
    plan=plan_missions(packs,initial,missions)
    states={c['status'] for step in plan for c in step['checks'].values()}
    checks=dict(p40_rated_scan_window='pass' if secs<=power['typical_runtime_s'] else 'fail',
                p40_nominal_single_sweep='pass' if peak<=nominal else 'fail',
                rover_runtime_ceiling=('unknown' if not trace else
                    'fail' if packs['rover']['runtime_exceeded'] else 'pass'),
                reserve=('fail' if states & {'HOLD_RESERVE','HOLD_RUNTIME','AWAIT_CHARGE_CONFIRMATION',
                                             'HOLD_CHARGE_UNKNOWN'} else
                         'pass' if states=={'READY'} else 'unknown'),
                rover_charge_time='unknown',rover_duty_energy='unknown',
                scanner_ready_charge='unknown',scanner_overhead='unknown',
                unattended_recharge='unknown')
    gaps=['58 Ah pack charge interval, load trace, usable Wh, safe reserve and dock controls unavailable.',
          'Scanner SOC, pack health, startup, transfer, standby, temperature and exact cycle missing.',
          'Unattended battery handling and site charger circuits not established.',
          'Stage overlap assumes simultaneous fixed starts. Robot availability while waiting is unknown.']
    if commissioning:
        checks.update(rover_charge_time='pass',rover_loaded_runtime='pass',
                      rover_duty_energy='pass' if matched else 'unknown')
        gaps[0]='Commissioning cycle only. Current usable Wh, reserve, dock controls and repeatability unverified.'
        if not matched:
            gaps.append('No reviewed energy measurement matching this motion digest and duration.')
    if initial is None:
        gaps.append('No fresh BMS energy and remaining mission budget supplied.')
    timeline=[dict(phase='fixed_concurrent',device_ids=[f'S{i:02d}' for i in IDS],
                   schedule_s=secs,actual_s=None,typical_scan_wh=count*typical,
                   maximum_power_scan_wh=count*peak,per_head_nominal_wh=nominal),
              dict(phase='handoff',actual_s=None,energy_wh=None),
              dict(phase='rover',duration_s=duration,measured_wh=devices['rover']['measured_wh'])]
    charge=dict(gkl341_count=charger['quantity'],schedule_s_by_pack_count=schedules,
                concurrent_pair_schedule_s=schedules['2'] if charger['quantity']>=count else None,
                requires='16 independent charger supplies and off-board pack handling. No automatic swap.',
                automatic_credit_wh=0,rover_charge_s=None,automatic_repeat_authorized=False)
    if commissioning:
        charge.update(rover_charge_s=devices['rover']['actual_charge_s'],
                      observed_from_soc=commissioning['cutoff_soc'],
                      basis='One reviewed cutoff-to-full cycle. No timed refill or partial-charge projection.')
    status=('HOLD_FAILED' if 'fail' in checks.values() else
            'HOLD_UNVERIFIED' if 'unknown' in checks.values() else 'READY')
    return dict(schema=1,profile=cfg['mobile_profile'],status=status,dispatch_allowed=status=='READY',
                engineering_simulation_only=True,actuation_authorized=False,
                rule3_verified=status=='READY',checks=checks,gaps=gaps,devices=devices,
                timeline=timeline,trace=trace,charging=charge,mission_count_requested=missions,
                missions=plan,mode='post_run' if trace else 'preflight',
                estimated_scan_plus_drive_s=secs+duration if trace else None,
                actual_mission_s=None,measurement_note='Conditioned estimates exclude overhead. '
                    'No SOC inferred. Rail references are alternative scenarios, never additional pack debits.')


def _assess(run_dir, initial, missions):
    try:
        config,p40=_inputs()
        trace=_trace(Path(run_dir),config,p40,(initial or {}).get('rover',{})) if run_dir is not None else None
        report=_report(config,p40,trace,initial,missions,load_reviewed(config,ROOT))
        if (trace is None and trial_enabled()) or (trace and trace.get('safety_trial')):
            delay=trace['known_powered_delay_s'] if trace else os.environ.get('GRAYMATTER_POWERED_DELAY_S')
            budget=mission_budget(config,p40,None if delay is None else float(delay),
                                  trace['duration_s'] if trace else 0.,missions)
            report['mission_budget']=budget
            within=budget['within_simulation_budget']
            report['checks']['powered_window']='pass' if within else 'fail'
            report['gaps'].append('Trial assumes all devices powered. Unreported overhead remains unknown.')
            if trace:
                report['checks']['operational_motion_caps']='pass' if trace['motion_caps_met'] else 'fail'
                if not trace['motion_caps_met']:
                    report.update(status='HOLD_FAILED',dispatch_allowed=False,rule3_verified=False)
                    report['gaps'].append('Observed acceleration outside simulation limits.')
            if not within:
                report.update(status='HOLD_FAILED',dispatch_allowed=False,rule3_verified=False)
                report['gaps'].append('Insufficient all-powered rating window. No recharge credited.')
        if run_dir is not None:
            report['run']=Path(run_dir).name
        return report
    except SafetyStop as exc:
        return dict(schema=1,mode='post_run',status='HOLD_FAILED',checks={'motion':'fail'},
                    run=Path(run_dir).name,dispatch_allowed=False,rule3_verified=False,
                    engineering_simulation_only=True,actuation_authorized=False,
                    devices={},timeline=[],missions=[],gaps=[str(exc)])
    except (OSError,ValueError,KeyError,TypeError,IndexError,OverflowError,AttributeError) as exc:
        unknown=isinstance(exc,(OSError,KeyError,UnsupportedProfile))
        return dict(schema=1,status='HOLD_UNVERIFIED' if unknown else 'HOLD_FAILED',
                    dispatch_allowed=False,rule3_verified=False,checks={'inputs':'unknown' if unknown else 'fail'},
                    engineering_simulation_only=True,actuation_authorized=False,
                    devices={},timeline=[],missions=[],gaps=[str(exc)])


def preflight(*,initial=None,missions=1):
    return _assess(None,initial,missions)


def audit(run_dir, *, missions=1, initial=None):
    return _assess(run_dir,initial,missions)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_dir',type=Path,nargs='?')
    parser.add_argument('--missions',type=int,default=1)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    report=_assess(args.run_dir,None,args.missions)
    payload=json.dumps(report,indent=2,allow_nan=False)+'\n'
    if args.output:
        with args.output.open('x',encoding='utf8') as fp:
            fp.write(payload)
    else:
        print(payload,end='')


if __name__=='__main__':
    main()
