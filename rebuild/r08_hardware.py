"""Read-only R08 hardware contract. Roster admissibility never grants actuation."""
import hashlib
import json
from pathlib import Path
from numbers import Integral

from .r08_mount import ASSETS, MASS_KG, TOOL_T_OPTICAL

BASE = Path(__file__).resolve().parent
MANIFEST = BASE/'r08_inventory.json'
LAYOUT = BASE.parent/'research'/'industrial'/'trial-p40-gst-r08.json'
STATION_IDS = (1,3,4,5,6,7,8,9,11,12,13,14,15,16,17)
ROSTER = [('fixed',15), ('base_rgbd',1), ('base_safety',2), ('base_imu',1), ('wrist',1)]


def inventory():
    return json.loads(MANIFEST.read_bytes())


def _require(ok, reason):
    if not ok:
        raise ValueError('R08 hardware: '+reason)


def validate(station_ids):
    """Accept one unordered inventory of unique physical IDs, not concatenated passes."""
    ids=list(station_ids)
    _require(all(isinstance(i,Integral) and not isinstance(i,bool) for i in ids) and
             tuple(sorted(ids))==STATION_IDS, 'expected 15 distinct fixed IDs excluding S02 and S10')
    raw=MANIFEST.read_bytes()
    cfg=json.loads(raw)
    data=LAYOUT.read_bytes()
    _require(hashlib.sha256(data).hexdigest()==cfg['layout_sha256'], 'changed layout')
    layout=json.loads(data)
    _require(layout['id']==cfg['layout']=='trial-p40-gst-r08'
             and layout['station_ids']==cfg['station_ids']==list(STATION_IDS)
             and [s['id'] for s in layout['stations']]==cfg['station_ids']
             and not any(s['inverted'] for s in layout['stations'])
             and layout['fixed_quantity']==15 and layout['reserved_mobile_sensor_count']==5
             and sum(d['quantity'] for d in layout['reserved_mobile_products'])==5,
             'inconsistent layout reservation')
    _require([(s['id'],s['quantity']) for s in cfg['sensors']]==ROSTER and
             sum(s['quantity'] for s in cfg['sensors'])==cfg['sensor_count']==cfg['cap']==20,
             'invalid sensor list or count')
    _require(cfg['platform']['model']=='RB-KAIROS+' and cfg['arm']['model']=='Universal Robots UR12e'
             and cfg['sensors'][-1]['article']=='ZVD2P-MR130'
             and cfg['sensors'][-1]['resolution']==[2448,2048]
             and cfg['wrist']['mount']=='ZVDA-MNT-OA111'
             and cfg['wrist']['site']=='mr130_optical', 'different robot or optical kit')
    _require([item['name'] for item in cfg['cad']]==['mr130','oa111'], 'missing CAD')
    for item in cfg['cad']:
        blob=(ASSETS/(item['name']+'.stl')).read_bytes()
        _require(hashlib.sha256(blob).hexdigest()==item['mesh_sha256'], 'mesh hash '+item['name'])
    wrist_mass=sum(MASS_KG.values())
    _require(MASS_KG=={'mr130':cfg['sensors'][-1]['mass_kg'],'oa111':cfg['wrist']['mount_mass_kg']}
             and wrist_mass<=cfg['arm']['payload_max_kg']
             and max(abs(TOOL_T_OPTICAL[i,j]-cfg['wrist']['tool_T_optical'][i][j])
                     for i in range(4) for j in range(4))<1e-12, 'mount transform or mass mismatch')
    _require(cfg['simulation_eligible'] is True and cfg['physical_ready'] is False
             and cfg['actuation_authorized'] is False and cfg['gaps'], 'invalid release scope')
    power=cfg['power']
    required=power['camera_required_supply_v']*power['camera_required_supply_a']
    available=power['tool_output_v']*power['tool_dual_pin_a']
    _require(required==120 and available==48 and power['approved_auxiliary_w'] is None,
             'power evidence changed')
    return dict(simulation_eligible=True, physical_ready=False, actuation_authorized=False,
                sensor_count=20, fixed_count=15, mobile_count=5, station_ids=list(STATION_IDS),
                scope=cfg['scope'], bare_payload_kg=wrist_mass, gaps=cfg['gaps'],
                tool_io_shortfall_w=required-available, certified_spare_w=None,
                sensor_power_verified=False, inventory_sha256=hashlib.sha256(raw).hexdigest(),
                layout_sha256=cfg['layout_sha256'])


if __name__=='__main__':
    print(json.dumps(validate(STATION_IDS), indent=2))
