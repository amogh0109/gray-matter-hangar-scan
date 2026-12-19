"""Independent native-range and registration replay of the bounded R11 smoke."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from .r08_audit import corrected,project,WIRE,sha,check


def audit(folder):
    receipt_path=folder/'receipt.json';receipt=json.loads(receipt_path.read_bytes())
    detail=receipt['detail'];fit=detail['fit']
    plan_path=folder/'measured-plan.json';plan=json.loads(plan_path.read_bytes())
    check(sha(plan_path)==receipt['measurement_plan_sha256'] and
        sha(folder/'physics-seating.json')==receipt['physics_seating_sha256'] and
        plan['window']==detail['window'] and plan['frozen'] and fit['accepted'],'Changed smoke evidence')
    nav=folder/detail['evidence']
    check(sha(nav)==fit['measurement_sha256']==plan['nav_sha256'],'Changed measured coarse survey')
    with np.load(nav,allow_pickle=False) as f:
        a,e=f['full_azimuth'],f['full_elevation']
        origin,rotation=f['origin'],f['rotation']
        ca,ce=f['azimuth'],f['elevation'];ranges=f['ranges']
        check(ranges.size==receipt['coarse_rays'] and int(f['noise_sequence'])==1000,'Coarse grid/sequence')
        i,j=divmod(plan['raw_coarse_ray'],len(ce));depth=ranges[i,j]
        check(np.isfinite(depth) and depth>0,'Invalid frozen target measurement')
        h=depth*np.cos(ce[j])
        row=(np.array([[h*np.cos(ca[i]),h*np.sin(ca[i]),depth*np.sin(ce[j])]])@rotation.T+origin).astype('<f4')
        np.testing.assert_array_equal(corrected(row,fit)[0],np.asarray(plan['anchor'],dtype='<f4'))
    pose=origin,rotation,(np.cos(a),np.sin(a),np.cos(e),np.sin(e))
    raw=hashlib.sha256();xyz=hashlib.sha256();total=0;last=-1
    c0,c1,r0,r1=detail['window']
    with (folder/detail['raw']).open('rb') as stream:
        while len(block:=np.fromfile(stream,dtype=WIRE,count=250000)):
            ids=block['index'];c,r=np.divmod(ids,len(e))
            check(int(ids[0])>last and (ids[1:]>ids[:-1]).all() and
                  ((c>=c0)&(c<c1)&(r>=r0)&(r<r1)).all() and
                  np.isfinite(block['range']).all() and (block['range']>0).all(),'Invalid or duplicate native measured ray')
            raw.update(block);points=corrected(project(block,pose),fit)
            check(np.isfinite(points).all(),'Nonfinite independently reconstructed XYZ')
            xyz.update(points);total+=len(block);last=int(ids[-1])
    check(total==detail['points'] and raw.hexdigest()==detail['raw_sha256'] and
        xyz.hexdigest()==detail['xyz_sha256'],'Native range or calibrated XYZ digest changed')
    seconds=3246*(c1-c0)*(r1-r0)/(len(a)*len(e))
    source=Path(__file__).resolve().parents[1]/'research/industrial/release09/p40-extended-power.json'
    hardware=json.loads(source.read_bytes());pack=hardware['external_battery_candidate'];scanner=hardware['scanner']
    # Independently restate the explicitly selected engineering assumptions.
    usable=pack['nominal_nameplate_lower_source_wh']*.8*.95
    stage_duration=20.+2*(58.+seconds)
    smoke_duration=60.+stage_duration
    pre=60.+2*scanner['full_native_sweep_s']
    energy={}
    for profile,power in (('nominal',scanner['typical_w']),('max',scanner['max_w'])):
        cap=min(usable*3600/power,pack['manufacturer_external_typical_continuous_runtime_s'])
        energy[profile]=dict(power_w=power,selected_head_smoke_s=smoke_duration,
            modeled_smoke_wh=smoke_duration*power/3600,
            post_two_full_survey_allowance_s=cap-pre,
            hypothetical_after_one_adaptive_stage_allowance_s=cap-pre-stage_duration,
            typical_charge_s=pack['manufacturer_external_typical_full_charge_s'],
            charge_cutoff_s=pack['manufacturer_charge_timeout_s'],charge_credit_wh=0)
    result=dict(scope='Independent read-only measurement replay; no scoring or new rays',
        original_receipt_sha256=sha(receipt_path),nav_sha256=sha(nav),
        coarse_rays=receipt['coarse_rays'],native_detail_rays=detail['rays'],registered_rows=total,
        raw_sha256=raw.hexdigest(),xyz_sha256=xyz.hexdigest(),frozen_target_verified=True,
        heldout_abs_mm_percentiles=[50,90,99],before=fit['holdout_abs_mm_before'],after=fit['holdout_abs_mm_after'],
        physics_only_power_first_hits=receipt['physics_only_power_first_hits'],wall_s=receipt['wall_s'],
        native_window_raster_lower_s=seconds,engineering_energy_source_sha256=sha(source),engineering_energy_scenarios=energy,
        physical_ready=False)
    with (folder/'independent-audit.json').open('x',encoding='utf8') as file:json.dump(result,file,indent=2,allow_nan=False)
    print(json.dumps(result,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path)
    audit(p.parse_args().folder)
