"""Read-only capacity/time forecast for an inactive 18-P40 scenario."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil

from .r08_capture import require
from .r11_storage import configuration
from .r11_power import engineering

# Scenario B from the measured-only hardware review. These are preinstallation
# proposals, not runtime targets or an approved sensor roster.
ADDITIONS={2:(-4.,-27.2,1.65),18:(15.5,-27.2,1.65),19:(19.5,27.2,1.65)}


def check(output,fixed,surveys):
    output,_,storage=configuration(output=output,external_only=True)
    old=json.loads((fixed/'run.json').read_bytes())
    require(old['layout_variant']=='s04' and len(old['installed_layout'])==15,'Unexpected baseline layout')
    layout=old['installed_layout']
    old_hash=hashlib.sha256(json.dumps(layout,sort_keys=True,separators=(',',':')).encode()).hexdigest()
    require(old_hash==old['physical_layout_sha256']=='997ed1c7ba94780c20cd9a86ced6c0fba722871f2b759994bb3422509999d533',
            'Changed S04 source layout')
    stations=sorted([*layout,*[dict(id=k,xyz=list(x),inverted=False) for k,x in ADDITIONS.items()]],key=lambda x:x['id'])
    require(len(stations)==18 and len({s['id'] for s in stations})==18 and 10 not in {s['id'] for s in stations},
            'Invalid proposed layout IDs')
    from .r10_native_capture import FLOOR, PRIMARY_SPARE
    free=shutil.disk_usage(output).free
    full_capacity=surveys*18*(storage['head_allowance']+storage['nav_allowance'])
    # Six concurrent logical batches is only a retention planning example.
    coarse=6*18*storage['nav_allowance']
    detail=1000*1790**2*8
    rover=200*116_000_000
    fixed_guards=FLOOR+PRIMARY_SPARE+100_000_000+4*(1790**2*8+1_000_000)
    energy=engineering()
    nominal=energy['capacity_wh']*3600/60-(surveys*3246+energy['startup_s'])
    peak=energy['capacity_wh']*3600/95-(surveys*3246+energy['startup_s'])
    measured_wall=(1233.98 if surveys==1 else 2266.48)*18/15
    return dict(status='HOLD_18_HEAD_APPROVAL_AND_INTEGRATION',
        hardware_count_conservative=23,conditional_factory_product_count=20,
        installed_ids=[s['id'] for s in stations],proposed_stations=stations,
        baseline_layout_sha256=old_hash,proposed_layout_sha256=hashlib.sha256(
            json.dumps(stations,sort_keys=True,separators=(',',':')).encode()).hexdigest(),
        surveyed_heads=18,surveys=surveys,logical_rays=18*80555*32446*surveys,
        actual_free_bytes=free,modeled_full_retention_bytes=full_capacity,
        optional_detail_rover_raw_allowance_bytes=coarse+detail+rover,
        guard_bytes=fixed_guards,capacity_forecast_fits=free>=full_capacity+coarse+detail+rover+fixed_guards,
        survey_gpu_wall_seconds_linear_forecast=measured_wall,
        physical_survey_seconds=surveys*3246,nominal_remaining_powered_seconds=nominal,
        max_remaining_powered_seconds=peak,claim='Planning and capacity estimate; no coverage prediction or enabled acquisition.',
        required_changes=['Approved factory bundle and product-level cap','18 ID-safe scene and whole fixed pipeline',
         '18 ID-safe calibration, support mask and power ledger','Fresh physical scene and its real contact audit',
         'Fresh full survey inputs only; no R11 measurement reuse'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-volume',type=Path,required=True)
    p.add_argument('--fixed',type=Path,required=True)
    p.add_argument('--surveys',type=int,choices=(1,2),default=2)
    a=p.parse_args()
    print(json.dumps(check(a.output_volume,a.fixed,a.surveys),indent=2))
