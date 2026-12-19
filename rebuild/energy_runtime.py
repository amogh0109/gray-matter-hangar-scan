"""Pack-level reserve and charging checks. No simulator or filesystem access."""
import math


def _nonnegative(x):
    return type(x) in (int,float) and math.isfinite(x) and x >= 0


def reserve_check(available_wh, reserve_wh, remaining_wh, *, docked=False, charge_s=None):
    """Use fresh usable Wh, including the safe stop/return in remaining_wh.

    Caller must invalidate stale readings. A positive charge allowance is
    scheduling information only. Never infer charge gained from the clock.
    """
    result = dict(status='HOLD_UNVERIFIED', dispatch_allowed=False,
                  headroom_wh=None, charge_wait_s=None)
    if type(docked) is not bool or not all(map(_nonnegative,
                                               (available_wh,reserve_wh,remaining_wh))):
        return result
    result['headroom_wh'] = available_wh - (reserve_wh+remaining_wh)
    if result['headroom_wh'] >= 0 and available_wh > 0:
        result.update(status='VERIFY_UNDOCK' if docked else 'READY', dispatch_allowed=not docked)
    elif not docked:
        result['status'] = 'HOLD_RESERVE'
    elif _nonnegative(charge_s) and charge_s > 0:
        result.update(status='AWAIT_CHARGE_CONFIRMATION', charge_wait_s=charge_s)
    else:
        result['status'] = 'HOLD_CHARGE_UNKNOWN'
    return result


def battery_trace(samples, *, now_s, max_gap_s):
    """Integrate a single pack's ROS BatteryState export in monotonic seconds.

    Supply 't' alongside the standard fields. Positive current is charging.
    Distinguish terminal input and output Wh. Neither estimates usable SOC.
    Reject missing/invalid samples, bad health, mixed batteries or stale data.
    """
    if not _nonnegative(now_s) or not _nonnegative(max_gap_s) or max_gap_s == 0:
        raise ValueError('Supply a current time and positive telemetry deadline')
    previous = None
    seconds = charged = drawn = 0.
    charging_since = confirmed_s = None
    for s in samples:
        t, volts, amps = (s.get(k) for k in ('t','voltage','current'))
        status = s.get('power_supply_status')
        if (not _nonnegative(t) or not _nonnegative(volts) or volts == 0
                or type(amps) not in (float,int) or not math.isfinite(amps)
                or s.get('present') is not True or s.get('power_supply_health') != 1
                or not s.get('serial_number') or type(status) is not int or status not in (1,2,3,4)
                or (status in (1,4) and amps < 0) or (status in (2,3) and amps > 0)):
            raise ValueError('Hold: missing or inconsistent battery telemetry')
        if status==1:
            if charging_since is None and amps>0:
                charging_since=t
                confirmed_s=None
        elif status==4:
            if charging_since is not None:
                confirmed_s=t-charging_since
                charging_since=None
        else:
            charging_since=None
        power = volts*amps
        if previous:
            last, p, serial = previous
            dt = t-last
            if not 0 < dt <= max_gap_s or s['serial_number'] != serial:
                raise ValueError('Hold: interrupted or mixed pack telemetry')
            # Trapezoids with a split at the zero crossing. Do not net out
            # terminal discharge against charge or assume charging efficiency.
            if p*power < 0:
                pos = max(p,power)
                neg = -min(p,power)
                charged += dt*pos**2/(2*(pos+neg))
                drawn += dt*neg**2/(2*(pos+neg))
            else:
                charged += dt*max(p+power,0.)/2
                drawn += dt*max(-p-power,0.)/2
            seconds += dt
        previous = t,power,s['serial_number']
    if not previous or seconds == 0 or not 0 <= now_s-previous[0] <= max_gap_s:
        raise ValueError('Hold: missing, stale or future trace')
    return dict(duration_s=seconds,terminal_input_wh=charged/3600,
                terminal_output_wh=drawn/3600,full_confirmed=status==4,
                observed_charge_to_full_s=confirmed_s,
                charging=status==1,serial_number=previous[2])


def charge_update(samples, *, now_s, max_gap_s, serial_number, docked, available_wh,
                  reserve_wh, remaining_wh, charge_s=None):
    """Gate resumption after low reserve. Never move on a timer or charger signal alone.

    While connected require an observed charge-to-full before undocking.
    After disconnect require fresh healthy readings and measured available Wh.
    The caller owns motor interlocks, safe docking, and serial identity.
    """
    held=dict(status='HOLD_UNVERIFIED',dispatch_allowed=False)
    try:
        log=battery_trace(samples,now_s=now_s,max_gap_s=max_gap_s)
    except (ValueError,TypeError,AttributeError,OverflowError) as error:
        return dict(held,reason=str(error))
    if log['serial_number']!=serial_number or type(docked) is not bool:
        return dict(held,reason='Unverified dock or pack identity')
    if log['charging'] and not docked:
        return dict(held,reason='Charging while undocked')
    if not docked and log['observed_charge_to_full_s'] is None:
        return dict(held,reason='Charge completion not observed')
    gate=reserve_check(available_wh,reserve_wh,remaining_wh,docked=docked,charge_s=charge_s)
    if docked and gate['status']=='VERIFY_UNDOCK' and (
            not log['full_confirmed'] or log['observed_charge_to_full_s'] is None):
        gate.update(status='AWAIT_CHARGE_CONFIRMATION')
    return dict(gate,telemetry=log)


def plan_missions(packs, initial, missions=1):
    """Synchronized mission gate. No cross-pack borrowing or timed refills.

    State by pack: available_wh from BMS, reserve_wh, docked, and an
    independently established remaining_wh for this entire duty including
    idle, auxiliaries and return. Missing any required term is a hold.
    A hypothetical debit for the next identical mission never credits a
    charge. After charging, call again with new measurements.
    """
    if type(missions) is not int or not 1 <= missions <= 1000 or not packs:
        raise ValueError('Need named packs and 1 to 1000 audit repetitions')
    states={k:dict(v) for k,v in (initial or {}).items()}
    if states.keys()-packs.keys():
        raise ValueError('Unknown battery ID')
    results=[]
    for seq in range(1,missions+1):
        checks={}
        for name, spec in packs.items():
            state = states.get(name,{})
            available = state.get('available_wh')
            remaining = state.get('remaining_wh')
            if (_nonnegative(available) and available > spec['nominal_wh']
                    or not _nonnegative(remaining) or remaining == 0):
                available = None
            elif remaining < spec.get('minimum_budget_wh',0.):
                # Do not authorize from a budget that omits the scan allowance.
                available = None
            check = reserve_check(available,state.get('reserve_wh'),remaining,
                                  docked=state.get('docked'),charge_s=spec.get('charge_schedule_s'))
            if spec.get('runtime_exceeded'):
                check.update(status='HOLD_RUNTIME',dispatch_allowed=False)
            checks[name]=dict(check,available_wh=available if _nonnegative(available) else None,
                              remaining_wh=remaining if _nonnegative(remaining) else None)
        allowed=all(c['dispatch_allowed'] for c in checks.values())
        results.append(dict(mission=seq,dispatch_allowed=allowed,checks=checks))
        if not allowed:
            break
        for state in states.values():
            state['available_wh']-=state['remaining_wh']
    return results
