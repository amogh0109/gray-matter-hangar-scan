"""Audit a saved run with measured evidence only. Never called by acquisition."""
import argparse
import json
from pathlib import Path

import numpy as np
import pygame

from .engine_tests import verify_run
from .mobile_scan import read_ply
from .mobile_scan_registration import deproject, world
from .runner import digest, read_json, verify_outputs
from .split_storage import output


def audit_retention(fusion, evidence):
    """When raw foreground is available, check every retained pixel and rejection count."""
    if "raw_points" not in fusion:
        return None
    reason = evidence["reason"]
    raw, depth = evidence["raw_pixel"], evidence["raw_depth_mm"]
    retained, z = evidence["pixel"], evidence["depth_mm"]
    assert len(reason) == len(raw) == len(depth) == fusion["raw_points"]
    assert np.all((raw >= 0) & (raw < np.prod(fusion["resolution"])))
    low, high = np.array(fusion["range_m"]) * 1000
    assert np.all((depth >= low) & (depth <= high))
    names = ("retained","insufficient_support","depth_disagreement","unstable_neighborhood","point_budget")
    if "pose_uncertain" in fusion["retention"]:
        names+=("pose_uncertain",)
    assert reason.dtype.kind in "iu" and np.all((reason>=0)&(reason<len(names)))
    assert sum(fusion["retention"][name] for name in names)==len(reason)
    assert fusion["retention"]["retained"]==len(retained)==len(z)
    for i,name in enumerate(names):
        assert np.count_nonzero(reason==i)==fusion["retention"][name]
    start = 0
    for f in fusion["frames"]:
        assert f["raw_start"] == start
        s = slice(start,start+f["raw_count"])
        k = slice(f["start"],f["start"]+f["added"])
        keep = reason[s] == 0
        np.testing.assert_array_equal(raw[s][keep],retained[k])
        np.testing.assert_array_equal(depth[s][keep],z[k])
        start += f["raw_count"]
    assert start == len(reason)
    return fusion["retention"]


def validate_support_mask(mask,sids):
    """Live masks use station ID minus one. Never apply compact layout ordinals."""
    ids=[int(i) for i in sids]
    if len(set(ids))!=len(ids) or any(i<1 or i>20 or i==10 for i in ids):
        raise ValueError("Unexpected live support IDs")
    allowed=sum(1<<(i-1) for i in ids)
    observed=int(np.bitwise_or.reduce(mask.ravel(),initial=0))
    if observed & ~allowed or allowed>=1<<(mask.itemsize*8):
        raise ValueError("Support bit mask is inconsistent with live IDs")
    return observed


def verify_native(out):
    """Bounded read-only reconstruction from nominal angles, saved ranges and estimated extrinsics."""
    from .engine_registration import Observation
    from .engine_scene import raster
    from .hardware import sensor_config
    from .native import EVIDENCE
    from plyfile import PlyData
    report=read_json(out/"run.json")
    from . import p40_trial
    fmt=report["evidence_format"]
    is_p40=report["model"]==p40_trial.MODEL
    if is_p40:
        config,(az,el),physics=p40_trial.settings()
        assert report["acquisition"]["mode"]==physics["mode"]
        assert fmt["angular_vectors_rad"]==["full_azimuth","full_elevation"]
    else:
        config=sensor_config()
        assert report["model"]==config["model"]
        az,el=raster(config,"1/1",1)
    near,far=config["range_m"]
    assert fmt.get("range_m",[.5,150.])==[near,far]
    dims=report["acquisition"]["physical_grid"]
    assert dims==[len(az),len(el)]==[fmt["columns"],fmt["rows"]]
    assert fmt["navigation_index_stride"]==16
    assert report["acquisition"]["stride"]==1
    gst=report.get("layout") in p40_trial.SUPPORTED
    if gst:
        from research.industrial.p40_gst_checks import keep_measured
        acq=report["acquisition"]
        assert acq["mount"]==dict(tripod="Leica GST120-9 667301",tribrach="GDF323 777970",star="GST4 332200")
        physical=read_json(out/"physics-seating.json")
        assert physical["verified"] and not physical["collisions"]
        assert len(physical["planned_seating"])==acq["verified_seats"]==48
        expected_pads={f"S{s['id']:02}_GST4_pad{i}" for s in report["stations"] for i in range(3)}
        assert {event["parts"][1] for event in physical["planned_seating"]}==expected_pads
        assert all("hangar" in e["parts"] and expected_pads.intersection(e["parts"])
                   for e in physical["raw_events"])
        eyes=np.array([s["xyz"] for s in report["stations"]])
        margin=acq["fixture_margin_m"]
        assert abs(margin-.005-3*max(s["planeRmsM"] for s in report["stations"]))<1e-10
        assert acq["candidate_count"]-acq["fixture_rejected"]==report["points"]
    count=0
    ply=PlyData.read(str(out/"scan.ply"),mmap="r")
    assert not ply.text and ply.byte_order=="<" and ply["vertex"].count==report["points"]
    with np.load(out/"evidence/mobile_support.npz",allow_pickle=False) as support:
        assert np.all(support["columns"]==len(az)) and np.all(support["rows"]==len(el))
        assert support["sids"].tolist()==[x["id"] for x in report["stations"]]
        validate_support_mask(support["mask"],support["sids"])
    with (out/"scan.ply").open("rb") as f:
        f.seek((out/"scan.ply").stat().st_size-12*report["points"])
        for s in report["stations"]:
            assert s["offset"]==count and s["valid"]>=s["points"]
            with np.load(out/s["evidence"],allow_pickle=False) as obs:
                if "angular_vectors_rad" in fmt:
                    for name,axis in (("full_azimuth",az),("full_elevation",el)):
                        assert obs[name].dtype==np.float64 and np.all(np.diff(obs[name])>0)
                        np.testing.assert_array_equal(obs[name],axis)
                r,t=obs["rotation"],obs["origin"]
                np.testing.assert_array_equal(t,s["xyz"])
                np.testing.assert_array_equal(r,s["rotation"])
                np.testing.assert_array_equal(obs["azimuth"],az[8::16])
                np.testing.assert_array_equal(obs["elevation"],el[8::16])
                nav=obs["ranges"]
            template=Observation(az,el,nav)
            last=-1
            with (out/s["retained"]).open("rb") as measurements:
                for start in range(0,s["points"],250000):
                    n=min(250000,s["points"]-start)
                    raw=np.fromfile(measurements,dtype=EVIDENCE,count=n)
                    idx,d=raw['ray_index'],raw['range_m']
                    assert len(idx)==n and int(idx[0])>last and (idx[1:]>idx[:-1]).all()
                    last=int(idx[-1])
                    assert last<len(az)*len(el) and np.all((d>=near)&(d<=far))
                    i,j=np.divmod(idx,len(el))
                    keep=((i%16)==8)&((j%16)==8)
                    np.testing.assert_array_equal(nav[i[keep]//16,j[keep]//16],d[keep])
                    expected=template.directions(idx)*d[:,None]@r.T+t
                    xyz=np.fromfile(f,dtype="<f4",count=3*n).reshape(-1,3)
                    assert np.max(np.abs(xyz-expected))<3e-6
                    if gst:
                        # Independent broad phase on horizontal bounds before checking the
                        # calibrated exclusion mask. No actual fixture coordinates here.
                        x,y=xyz[:,0],xyz[:,1]
                        nearx=(eyes[:,0]>=x.min()-.55-margin)&(eyes[:,0]<=x.max()+.55+margin)
                        neary=(eyes[:,1]>=y.min()-.55-margin)&(eyes[:,1]<=y.max()+.55+margin)
                        if np.any(nearx&neary):
                            assert keep_measured(xyz,eyes,margin).all()
                    count+=n
                assert not measurements.read(1)
        assert not f.read(1) and count==report["points"]
    return count


def verify_trace(out, report):
    """Read-only audit of physics evidence, isolated from any control code."""
    sweep=report.get("sweep",{})
    trace=sweep.get("trace")
    if not trace:
        if sweep.get("intervals",0):
            raise ValueError("Missing interval trace")
        return None
    name="mobile-physics-motion.bin"
    assert trace["file"]==name and trace["format"]=="<9dB"
    assert digest(out/name)==trace["sha256"]
    dtype=np.dtype([("t","<f8"),("q","<f8",7),("margin","<f8"),("result","u1")])
    assert (out/name).stat().st_size==trace["rows"]*dtype.itemsize
    assert trace["rows"]==sweep["intervals"]+1
    data=np.memmap(out/name,mode="r",dtype=dtype)
    assert data["result"][0]==0
    last=None
    codes=np.zeros(5,dtype="i8")
    for offset in range(0,len(data),100000):
        rows=data[offset:offset+100000]
        for k in ("t","q","margin"):
            assert np.isfinite(rows[k]).all()
        if last is not None:
            assert abs(rows["t"][0]-last-.005)<1e-9
        assert np.all(np.abs(np.diff(rows["t"])-.005)<1e-9)
        last=rows["t"][-1]
        values=rows["result"]
        assert np.all(values<=4)
        assert np.all(rows["margin"][values==1]>0)
        codes+=np.bincount(values,minlength=5)
    assert codes[0]==1 and codes[3]+codes[4]<=1
    if codes[3]:
        assert data["result"][-1]==3 and report["collisions"]
    if codes[4]:
        assert data["result"][-1]==4 and report["hull_stops"]
    assert last>=report["duration_s"]-1e-4
    return dict(rows=len(data),sha256=trace["sha256"],codes=codes.tolist())


def verify_merge(out,merged_path):
    from .runner import cloud_layout
    fixed,fo=cloud_layout(out/"scan.ply")
    merged,mo=cloud_layout(merged_path)
    from .merged_stream import Cloud
    if isinstance(merged_path,Cloud):
        # Independent check of the actual PLY header as consumed by a client.
        expected=("ply\nformat binary_little_endian 1.0\ncomment metres Z up\n"
                  f"element vertex {merged}\nproperty float x\nproperty float y\nproperty float z\nend_header\n").encode()
        with merged_path.open("rb") as stream:
            assert stream.read(mo)==expected
    mobile=read_ply(out/"mobile.ply")
    assert fixed+len(mobile)==merged
    with (out/"scan.ply").open("rb") as src,merged_path.open("rb") as dst:
        src.seek(fo)
        dst.seek(mo)
        for i in range(0,fixed,250000):
            n=12*min(fixed-i,250000)
            block=src.read(n)
            assert len(block)==n and dst.read(n)==block
        for i in range(0,len(mobile),250000):
            block=mobile[i:i+250000].tobytes()
            assert block==dst.read(len(block))
        assert not dst.read(1)
    return fixed,merged,mobile


def audit(out, *, verified_fixed=None):
    if not __debug__:
        raise RuntimeError("Run with assertions enabled")
    if read_json(out/"run.json")["profile"]=="1/1":
        if verified_fixed is None:
            verify_native(out)
        else:
            from .runner import artifacts
            for name in artifacts(read_json(out/"run.json")):
                assert (out/name).samefile(verified_fixed/name)
    else:
        verify_run(out)
    summary = read_json(out/"summary.json")
    rebuilt = {"points": summary["points"]}
    verify_outputs(out, rebuilt)
    if "run_sha256" in summary:
        from .runner import digest as recorded_digest
        assert summary["mobile_profile"]==read_json(out/"run.json")["mobile_profile"]
        assert summary["run_sha256"]==recorded_digest(out/"run.json")
        assert summary["fusion_sha256"]==rebuilt["fusion_sha256"]
        from .runner import validate_mobile,SAFETY_FILE
        validate_mobile(read_json(out/"run.json"),read_json(out/"mobile.json"))
        assert summary["motion_sha256"]==recorded_digest(out/"mobile.json")
        if "safety_sha256" in summary:
            assert summary["safety_sha256"]==recorded_digest(out/"safety-sensors.json")==recorded_digest(SAFETY_FILE)
    if "mission_sha256" in summary or ("depth_noise_profile" in summary and summary.get("physics_sha256")):
        from .mission_report import verify
        verify(out,summary)
    if "energy_sha256" in summary:
        from .energy import audit as audit_energy
        assert summary["energy_sha256"]==digest(out/"energy.json")
        energy=read_json(out/"energy.json")
        assert energy==audit_energy(out) and energy["status"]==summary["energy_status"]
        assert not energy["actuation_authorized"] and energy["engineering_simulation_only"]
    if (out/"request.json").is_file():
        receipt=read_json(out/"request.json")
        assert receipt["summary_sha256"]==digest(out/"summary.json")
        assert all(summary[k]==v for k,v in receipt["outputs"].items())
        assert receipt.get("depth_noise_profile","legacy")==summary.get("depth_noise_profile","legacy")
        if "mobile_profile" in receipt:
            assert receipt["mobile_profile"]==summary["mobile_profile"]
    for k, value in rebuilt.items():
        assert value == summary[k], k
    assert digest(out/"scan.ply") == summary["fixed_sha256"]
    fixed,merged,mobile=verify_merge(out,output(out,"merged.ply"))
    fusion = read_json(out/"fusion.json")
    index = 0
    with np.load(out/"mobile_evidence.npz",allow_pickle=False) as evidence:
        retention = audit_retention(fusion,evidence)
        pixels, depths = evidence["pixel"], evidence["depth_mm"]
        assert len(pixels) == len(depths) == len(mobile)
        assert np.all((pixels >= 0) & (pixels < np.prod(fusion["resolution"])))
        low, high = np.array(fusion["range_m"]) * 1000
        assert np.all((depths >= low) & (depths <= high))
        for f in fusion["frames"]:
            assert index == f["start"]
            sl = slice(index, index + f["added"])
            if "depth_file" in f:
                exposure=out/f["depth_file"]
                assert f["stride"]==1 and f["rays"]==1280*720 and digest(exposure)==f["depth_sha256"]
                image=np.load(exposure,allow_pickle=False)
                assert image.shape==(720,1280) and image.dtype==np.uint16
                assert np.count_nonzero(image)==f["valid"]
                np.testing.assert_array_equal(image.ravel()[pixels[sl]],depths[sl])
            xyz = world(deproject(pixels[sl], depths[sl]), f["estimate"])
            np.testing.assert_array_equal(xyz.astype("<f4"), mobile[sl])
            index += f["added"]
    assert index == len(mobile)
    report = read_json(out/"mobile.json")
    assert report["points"] == len(mobile)
    camera = out/"camera"
    archive = read_json(camera/"index.json")
    frames = archive["frames"]
    if report.get("trajectory"):
        assert frames
    for frame in frames:
        assert frame["t"] <= report["duration_s"] + 1e-5
        im = pygame.image.load(camera/frame["file"])
        assert im.get_size() == (archive["width"],archive["height"])
    if frames:
        assert digest(camera/"latest.jpg") == digest(camera/frames[-1]["file"])
    return dict(fixed_reconstructed=fixed, mobile_reconstructed=index, retention=retention,
                merged_in_order=merged, decoded_frames=len(frames),
                route_decisions=len(report.get("replans",[])), status=report["status"],
                physics_trace=verify_trace(out,report))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("directory",type=Path)
    print(json.dumps(audit(cli.parse_args().directory), indent=2))

