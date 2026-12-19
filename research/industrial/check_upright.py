"""Empty-hangar installation precheck. No object, observations or navigation."""
from pathlib import Path
import json
import sys

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from rebuild import hardware
from rebuild.engine_scene import HANGAR, stl_bytes, model_from_meshes, rig
from rebuild.engine_contacts import contacts


def check():
    proposal = json.loads((HERE / "trial-upright.json").read_text())
    stations = proposal["stations"]
    assert stations[:8] == hardware.stations()[:8]
    assert len(stations) == 9 and all(not s["inverted"] for s in stations)
    support = proposal["s09_support"]
    setting = support["two_tube_setting_m"] + support["optical_above_tripod_setting_estimate_m"]
    assert abs(support["deck_top_m"] + setting - stations[8]["xyz"][2]) < 1e-6
    mesh = trimesh.load_mesh(HANGAR, process=False)
    lo, hi = mesh.triangles.min(axis=1), mesh.triangles.max(axis=1)
    screen = support["site_screen_only"]
    candidates = []
    for x, y, z in [stations[8]["xyz"], *proposal["alternative_sites_for_separate_preinstalled_trials_only"]]:
        # Test a necessary free-space envelope, never substitute it for hardware.
        dx, dy = screen["half_length_m"], screen["half_width_m"]
        if abs(x) > abs(y):
            dx, dy = dy, dx
        floor = support["deck_top_m"]
        lower = np.array([x-dx, y-dy, floor+screen["base_clearance_m"]])
        upper = np.array([x+dx, y+dy, floor+screen["height_m"]])
        candidates.append(int(((lo <= upper).all(1) & (hi >= lower).all(1)).sum()))
    model = model_from_meshes({"hangar":stl_bytes(HANGAR)}, hardware.mjcf_parts(rig(stations, 42017)))
    events = contacts(model)
    return dict(empty_hangar_only=True, head_contacts=events, geoms=model.ngeom,
                clearance_triangle_candidates=candidates,
                installation_approved=False, object_checked=False, supports_modeled=False)


if __name__ == "__main__":
    print(json.dumps(check(), indent=2))
