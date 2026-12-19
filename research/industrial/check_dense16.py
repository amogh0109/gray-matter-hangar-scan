"""Offline installation and resource checks, no object, scoring or sensing."""
import json
import math
from pathlib import Path
import sys

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from rebuild import hardware
from rebuild.engine_scene import HANGAR, stl_bytes, model_from_meshes, rig
from rebuild.engine_contacts import contacts


def check():
    d = json.loads((HERE/"trial-dense16.json").read_text())
    fixed = json.loads((HERE/d["sensor_contract"]).read_text())["fixed"]
    ids = d["station_ids"]
    assert ids == list(range(1, 10)) + list(range(11, 18))
    assert ids == [station["id"] for station in d["stations"]]
    assert len(set(tuple(s["xyz"]) for s in d["stations"])) == len(ids)
    assert not any(s["inverted"] for s in d["stations"])
    assert sum(row["quantity"] for row in d["reserved_mobile_products"]) == d["reserved_mobile_sensor_count"]
    assert d["reserved_mobile_sensor_count"] + len(ids) == 20
    assert sorted(s for row in d["tripods"] for s in row["station_ids"]) == ids
    mask = 0
    tri = trimesh.load_mesh(HANGAR, process=False).triangles
    lo, hi = tri.min(axis=1), tri.max(axis=1)
    candidates = []
    for slot, station in enumerate(d["stations"]):
        sid = station["id"]
        assert slot == d["bit_by_station_id"][str(sid)]
        mask |= 1 << slot
        tripod, = (row for row in d["tripods"] if sid in row["station_ids"])
        x,y,z = station["xyz"]
        floor = tripod["deck_z_m"]
        assert math.isclose(z-floor, tripod["estimated_plate_setting_m"] + tripod["estimated_optical_offset_m"])
        dx,dy = (.665,.8) if abs(x)>abs(y) else (.8,.665)
        lower,upper = [x-dx,y-dy,floor+.0001],[x+dx,y+dy,z+.17]
        candidates.append(int(((lo<=upper).all(1)&(hi>=lower).all(1)).sum()))
    assert mask == 65535
    model = model_from_meshes({"hangar":stl_bytes(HANGAR)},hardware.mjcf_parts(rig(d["stations"],42017)))
    events = contacts(model)
    rays = math.prod(fixed["profiles"]["1/1"])
    assert rays == d["rays_per_station"]
    total = len(ids)*rays
    rates = [122000, 244000, 488000, 500000, 976000, 2000000]
    return dict(head_contacts=events,geoms=model.ngeom,occupied_screen_candidates=candidates,
                mask=mask,perception_slots=len(ids)+d["reserved_mobile_sensor_count"],
                raw_directions=total,float32_bytes=4*total,
                minimum_bytes_if_600M_cap=4*total+600000000*20+4*1024**3,
                heads_and_tripods_usd_reference=len(ids)*(57894+1505),
                rate_sensitivity_only=[dict(sps=r, seconds=round(rays/r,2),
                    wh_at_32w=round(rays/r*32/3600,2)) for r in rates],
                object_checked=False, supports_modeled=False, deployment_approved=False)


if __name__ == "__main__":
    print(json.dumps(check(),indent=2))
