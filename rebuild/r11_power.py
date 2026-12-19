"""Catalog-backed external-only P40 engineering energy and timing profile."""
from pathlib import Path
import math
import json

from .r10_power import profile as catalog_profile
from .r08_capture import require

ROOT=Path(__file__).resolve().parents[1]
EVIDENCE=ROOT/'research/industrial/release09/p40-extended-power.json'


def engineering(*,scenario='nominal',usable_fraction=.8,reserve_fraction=.05,startup_s=60.,stage_overhead_s=20.,timing_factor=2.):
    nominal=catalog_profile(EVIDENCE)
    require(0<usable_fraction<=1 and 0<=reserve_fraction<1 and
            all(math.isfinite(v) and v>=0 for v in (startup_s,stage_overhead_s)) and
            math.isfinite(timing_factor) and timing_factor>=1,'Invalid powered engineering allowance')
    usable=nominal['capacity_wh']*usable_fraction
    reserve=usable*reserve_fraction
    powers=json.loads(EVIDENCE.read_bytes())['scanner']
    require(scenario in ('nominal','max') and powers['typical_w']==60 and powers['max_w']==95,
            'Unexpected source-backed P40 operating power')
    draw=powers['typical_w'] if scenario=='nominal' else powers['max_w']
    return dict(nominal,mode='r11-powered',catalogue_capacity_wh=nominal['capacity_wh'],
        capacity_wh=usable-reserve,usable_wh=usable,reserve_wh=reserve,
        scenario=scenario,operating_w=draw,typical_w=powers['typical_w'],
        typical_runtime_basis='Manufacturer typical 27000 s at unspecified duty; capped separately',
        usable_fraction=usable_fraction,reserve_fraction=reserve_fraction,
        startup_s=startup_s,stage_overhead_s=stage_overhead_s,timing_factor=timing_factor,
        charge_cutoff_s=21600.,charge_credit_wh=0,physical_dispatch=False,
        initial_charge_model='Catalog-based simulated full charge; delivered SOC unknown',
        timing_basis='Engineering conservative timing multiplier and allowance, not measured hardware window duration',
        charging_status='Off-board charging typical 12600 s; 21600 s cutoff; no charge credited during acquisition',
        limitations=nominal['limitations']+['Usable fraction, reserve, startup and window-time multiplier are explicit engineering assumptions',
            '60 W nominal is not a maximum-load endurance guarantee; 95 W stress status is separately retained'])
