"""Read-only continuity checks for completed full-pitch P40 rover replays.

Uses the recorded display trajectory only for playback validation. Never called
by the scanner, registration or motion planner. No object model or score input.
"""
from collections import Counter
import json
from pathlib import Path
import sys

import numpy as np

from .runner import cloud_layout, read_json


def verify(folder):
    if not __debug__:
        raise RuntimeError("Enable assertions for evidence checks")
    scan, proposal, drive, fusion, camera = [
        read_json(folder / file) for file in
        ("run.json", "proposal.json", "mobile.json", "fusion.json", "camera/index.json")
    ]
    assert scan["profile"] == "1/1" and scan["acquisition"]["stride"] == 1
    installed = [s["id"] for s in scan["stations"]]
    assert installed == list(range(1, 10)) + list(range(11, 18))
    assert drive["evidence"]["sources"] == [f"S{i:02}" for i in installed]
    assert len(installed) + 4 <= 20
    count, offset = cloud_layout(folder / "scan.ply")
    assert count == proposal["source_points"] == fusion["fixed_points"]
    targets = {s["index"]: s for s in proposal["stops"]}
    assert len(targets) == len(proposal["stops"])
    with (folder / "scan.ply").open("rb") as ply:
        for i, stop in targets.items():
            assert 0 <= i < len(proposal["path"]) and 0 <= stop["row"] < count
            ply.seek(offset + 12 * stop["row"])
            np.testing.assert_array_equal(np.frombuffer(ply.read(12), "<f4"), stop["aim"])
    plans = drive["replans"]
    for plan in plans:
        assert 0 <= plan["time"] <= plan["ended"] <= drive["duration_s"]
        if plan["aim"] is not None:
            np.testing.assert_array_equal(plan["aim"], targets[plan["index"]]["aim"])
    track = drive["trajectory"]
    wheel = np.asarray([frame["wheels"] for frame in track])
    assert wheel.shape == (len(track), 4) and np.isfinite(wheel).all()
    movement = np.count_nonzero(np.diff(wheel, axis=0), axis=0)
    if drive["executed_distance_m"] > 0:
        assert np.all(movement > 0)
    clock = np.array([frame["time"] for frame in track])
    footage = np.array([frame["t"] for frame in camera["frames"]])
    for values in (clock, footage):
        assert np.all(np.diff(values) > 0)
        assert 0 <= values[0] <= values[-1] <= drive["duration_s"] + 1e-5
    assert abs(clock[-1] - drive["duration_s"]) < 1e-5
    sensing = drive["sensing"]
    assert list(sensing["rays_per_frame"].values()) == [541, 541]
    assert sensing["camera_views"] == len(fusion["frames"])
    assert all(f["rays"] == 1280 * 720 and f["stride"] == 1 for f in fusion["frames"])
    if "support_check" in scan["acquisition"]:
        for name in ("physics-seating.json", "mobile-physics-seating.json"):
            contacts = read_json(folder / name)
            assert contacts["verified"] and len(contacts["planned_seating"]) == 48
            assert not contacts["collisions"]
        assert contacts["fixed_stage_match"] and drive["support_audit"]["fixed_stage_match"]
    clearances = [p["observed_clearance_m"] for p in plans if p["observed_clearance_m"] is not None]
    return dict(run=folder.name, targets_in_fixed_ply=len(targets), visited=len(drive["visited"]),
                decisions=len(plans), outcomes=Counter(p["outcome"] for p in plans),
                map_after=drive["evidence"]["map_final"],
                minimum_reported_view_clearance_m=min(clearances, default=None),
                clearance_limit="Planning map at selected views only. No swept safety guarantee.",
                trajectory_samples=len(track), wheel_updates=movement.tolist(),
                camera_frames=len(footage), max_camera_interval_s=float(np.diff(footage).max()),
                depth_views=sensing["camera_views"], paired_laser_sweeps=sensing["frames"],
                collisions=scan["collisions"] + drive["collisions"], hull_stops=drive["hull_stops"])


if __name__ == "__main__":
    print(json.dumps(verify(Path(sys.argv[1])), indent=2, allow_nan=False))
