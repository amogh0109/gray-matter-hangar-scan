"""Bounded full native acquisition and measured-only registration for the fixed rig."""
from pathlib import Path
import json
import shutil
import os
from . import split_storage as split
from . import p40_trial
import time
import numpy as np
import mujoco as mj

from . import hardware, scene_layout
from .engine_contacts import contacts
from .engine_registration import Observation, estimate
from .engine_scene import HANGAR, model_from_meshes, rig, scene, stl_bytes

COLUMNS=128
INDEX_STRIDE=16
EVIDENCE=np.dtype([('ray_index','<u4'),('range_m','<f4')])
MAX_POINTS=600_000_000
MIN_FREE=4*1024**3


def concurrent_reserve():
    other=int(os.environ.get("GRAYMATTER_OTHER_RESERVE_GIB","0"))
    if other<0:
        raise ValueError("Negative reservation")
    return other*1024**3


def guard(directory, remaining=0):
    free=split.available(directory) if split.configured() else shutil.disk_usage(directory).free
    if free < MIN_FREE+concurrent_reserve()+remaining:
        raise OSError("Insufficient native storage. Keep 4 GiB in reserve plus unprocessed data.")


def buffer_count():
    count=int(os.environ.get("GRAYMATTER_CUDA_BUFFERS","1"))
    if count not in (1,2):
        raise ValueError("Select one or two CUDA buffers")
    return count


def range_blocks(station,columns):
    starts=range(0,columns,COLUMNS)
    if buffer_count()==2:
        from .native_buffers import exposures
        yield from exposures(station,starts,COLUMNS,columns)
    else:
        for k in starts:
            yield k,station.sample(k,min(COLUMNS,columns-k))


def sweep(path,config,grid,seed,out,scratch,progress,placements,sequence,collector=None):
    """Physics stage. No mesh identities or true transforms leave this function."""
    from .native_sensor import Station
    layout=rig(placements,seed)
    provider=hardware
    if config["model"]==p40_trial.MODEL:
        provider=p40_trial.provider(scene_layout.name())
        if any(s["inverted"] for s in placements):
            raise ValueError("Upright P40 only")
    model=scene(path,layout,provider)
    events=contacts(model)
    seats=p40_trial.inspect(model,events,scene_layout.name(),len(layout))
    if seats is not None:
        # The physical audit belongs to display and review only. No physical
        # seating coordinates enter the estimator, point records or navigation.
        (out/"physics-seating.json").write_text(json.dumps(seats,indent=2,allow_nan=False),encoding="utf8")
        events=seats["collisions"]
        if not seats["verified"] and not events:
            raise ValueError("Missing expected scanner support or seating")
    if events:
        (out/"run.json").write_text(json.dumps(dict(status="Stopped at fixture collision",
             collisions=events, duration_s=0., stations=[], points=0, fiducials=[],
             layout=scene_layout.name(),model=config["model"])),encoding="utf-8")
        raise ValueError("Station collision at placement")
    az,el=grid
    step=INDEX_STRIDE
    pick=slice(step//2,None,step)
    result=[]
    for setup in layout:
        sid=setup[0]
        station=Station(model,setup,config,seed,sequence)
        index=np.empty((len(az[pick]),len(el[pick])),dtype='<f4')
        valid=0
        # Scratch contains measured ranges only. Discard after each head is registered.
        with (scratch/f"S{sid:02}.ranges").open("xb") as spool:
            for start,block in range_blocks(station,len(az)):
                guard(scratch,block.nbytes)
                valid+=np.count_nonzero(block>0)
                block[block<=0]=np.nan
                index[start//step:start//step+len(block[pick])]=block[pick,pick]
                block.tofile(spool)
        obs=Observation(az[pick],el[pick],index)
        pose=estimate(obs)
        nav=f"evidence/S{sid:02}.npz"
        guard(out,obs.ranges.nbytes+2*split.MiB)
        np.savez(out/nav,origin=pose.origin,rotation=pose.rotation,azimuth=obs.azimuth,
                 elevation=obs.elevation,ranges=obs.ranges,index_stride=step,
                 full_azimuth=az,full_elevation=el)
        result.append((sid,pose,int(valid),nav))
        progress(f"S{sid:02} measured {valid:,} valid ranges on {len(az)*len(el):,} rays, pose estimated")
        if collector:
            collector.reduce(sid,pose)
    return result


def project(tables,indices,ranges,pose):
    ca,sa,ce,se=tables
    i,j=np.divmod(indices,len(ce))
    x=ranges*ce[j]
    pts=np.column_stack((x*ca[i],x*sa[i],ranges*se[j]))
    return (pts@pose.rotation.T+pose.origin).astype('<f4')


def stitch(out,scratch,estimates,grid,progress):
    from .mobile_clearance import StaticSupport
    from .native_sensor import MapFilter
    az,el=grid
    tables=(np.cos(az),np.sin(az),np.cos(el),np.sin(el))
    filt=MapFilter(model_from_meshes({'hangar':stl_bytes(HANGAR)}),
                   [e[1] for e in estimates],az,el)
    support=StaticSupport()
    count=0
    stations=[]
    def header(n):
        return ('ply\nformat binary_little_endian 1.0\ncomment metres Z up'+
                ' '*(12-len(str(n)))+f'\nelement vertex {n}\nproperty float x\nproperty float y\nproperty float z\nend_header\n').encode()
    temp=out/"scan.ply.part"
    with temp.open("xb") as cloud:
        cloud.write(header(0))
        for sid,pose,valid,nav in estimates:
            filename=f"evidence/S{sid:02}.bin"
            spool=scratch/f"S{sid:02}.ranges"
            initial=count
            lines=[]
            with spool.open("rb") as raw,(out/filename).open("xb") as saved:
                for start in range(0,len(az),COLUMNS):
                    if start%4096==0:
                        guard(out)
                    cols=az[start:start+COLUMNS]
                    block=np.fromfile(raw,dtype='<f4',count=len(cols)*len(el)).reshape(len(cols),len(el))
                    support.add(sid,pose.origin,pose.rotation,cols,el,block)
                    off=start*len(el)
                    selected=filt.select(pose,off,block)
                    if not len(selected):
                        continue
                    count+=len(selected)
                    if count>MAX_POINTS:
                        raise OSError("Native return cap exceeded, refusing partial cloud")
                    rec=np.empty(len(selected),dtype=EVIDENCE)
                    rec['ray_index']=selected+off
                    rec['range_m']=block.ravel()[selected]
                    xyz=project(tables,rec['ray_index'],rec['range_m'],pose)
                    lines.append(xyz[len(xyz)//2].tolist())
                    xyz.tofile(cloud)
                    rec.tofile(saved)
            stations.append(dict(id=sid,xyz=pose.origin.tolist(),inverted=bool(pose.rotation[2,2]<0),
                rotation=pose.rotation.tolist(),points=count-initial,offset=initial,
                lines=lines[::max(1,(len(lines)+47)//48)],evidence=nav,retained=filename,
                valid=valid,planeRmsM=pose.rms_m,planeInliers=pose.inliers))
            progress(f"S{sid:02} registered {count-initial:,} returns, cumulative {count:,}")
        cloud.seek(0)
        cloud.write(header(count))
    support.save(out)
    temp.replace(out/"scan.ply")
    return stations,count


def sensor_settings():
    if p40_trial.is_trial(scene_layout.name()):
        cfg,grid,acq=p40_trial.settings()
        if scene_layout.name() in p40_trial.SUPPORTED:
            cfg["mount"]=dict(tripod="Leica GST120-9 667301",tribrach="GDF323 777970",star="GST4 332200")
            layout=json.loads((scene_layout.ROOT/(scene_layout.name()+".json")).read_text(encoding="utf-8-sig"))
            covered=[]
            for group in layout["tripods"]:
                if (group["model"]!=cfg["mount"]["tripod"] or group["tribrach"]!=cfg["mount"]["tribrach"]
                    or group["spreader"]!=cfg["mount"]["star"] or len(group["station_ids"])!=group["qty"]):
                    raise ValueError("Installed support parts disagree with the active GST model")
                covered.extend(group["station_ids"])
            if sorted(covered)!=sorted(s["id"] for s in layout["stations"]):
                raise ValueError("Each GST station must have one complete assembly")
            acq.update(mount=cfg["mount"],support_check="physics-seating.json",
                       label=acq["label"]+" · GST120-9 + GST4")
        return cfg,grid,acq
    from .engine import profile_settings
    config=hardware.sensor_config()
    grid,acq=profile_settings(config,"1/1")
    if tuple(map(len,grid))!=(40960,17067):
        raise ValueError("Unexpected FARO full raster")
    return config,grid,acq


def run_native(path,out,progress=print,seed=42017,*,placements=None,sequence=0,acquire_only=False):
    start=time.monotonic()
    config,grid,acq=sensor_settings()
    acq["cuda_buffers"]=buffer_count()
    acq["concurrent_reserve_bytes"]=concurrent_reserve()
    if "support_check" in acq and placements is not None:
        raise ValueError("Supported trials require all sixteen installed heads")
    if acquire_only and acq.get("engineering_trial"):
        raise ValueError("Require one-raster streaming for P40")
    out=Path(out)
    out.mkdir(parents=True,exist_ok=True)
    heads=scene_layout.stations() if placements is None else placements
    from .native_stream import admission
    if acquire_only:
        guard(out,len(heads)*acq["rays_per_station"]*4+MAX_POINTS*20)
    else:
        admission(out,acq["rays_per_station"],len(heads))
        if split.configured():
            split.bind(out)
            acq.update(merged_storage="verified stream" if split.streaming() else "separate NTFS volume",
                       merged_reserve_bytes=split.extra())
    try:
        return _acquire(path,out,progress,seed,placements,sequence,acquire_only,start,config,grid,acq,heads)
    except BaseException:
        if not acquire_only and split.enabled(out):
            split.cleanup_survey(out)
        raise


def _acquire(path,out,progress,seed,placements,sequence,acquire_only,start,config,grid,acq,heads):
    from .native_stream import Collector
    (out/"evidence").mkdir()
    scratch=out/".measured"
    scratch.mkdir()
    collector=None if acquire_only else Collector(out,grid,progress,len(heads),acq.get("fixture_exclusion_m",.20),
                                                       supports="support_check" in acq)
    stations=sweep(path,config,grid,seed,out,scratch,progress,heads,sequence,collector)
    elapsed=time.monotonic()-start-(collector.filter_wall_s if collector else 0.)
    metadata=dict(profile="1/1",layout=scene_layout.name(),acquisition_wall_s=elapsed,
                  valid={sid:v for sid,_,v,_ in stations})
    (out/"acquired.json").write_text(json.dumps(metadata),encoding="utf8")
    progress("Acquisition complete. Filtering measured rays against the building")
    if acquire_only:
        progress("Pausing before navigation handoff")
        return metadata
    return finalize(out,stations,grid,acq,heads,config,elapsed,progress,placements,seed,sequence,collector)


def finalize(out,stations,grid,acq,heads,config,elapsed,progress,placements,seed,sequence,collector=None):
    start=time.monotonic()-elapsed
    scratch=out/".measured"
    if collector:
        start-=collector.filter_wall_s
        stations,count=collector.finish(stations)
        if collector.supports:
            acq.update(verified_seats=3*len(heads),fixture_margin_m=collector.margin,
                       fixture_rejected=collector.candidates-count)
        acq.update(raster_storage="one station",max_raster_bytes=collector.max_spool_bytes,
                   candidate_capacity=collector.capacity,candidate_count=collector.candidates,filter_wall_s=round(collector.filter_wall_s,3))
    else:
        stations,count=stitch(out,scratch,stations,grid,progress)
        for item in stations:
            (scratch/f"S{item['id']:02}.ranges").unlink()
    scratch.rmdir()
    import warp as wp
    report=dict(engine=f"MuJoCo {mj.__version__} + NVIDIA Warp {wp.__version__} ray adapter",
        model=config["model"],profile="1/1",acquisition=acq,duration_s=None,points=count,
        collisions=[],stations=stations,fiducials=[],registration="Measured wall and floor planes",
        status=(acq["label"] if acq.get("engineering_trial") else "1/1 full native angular sampling complete"),native_seed=seed,sequence=sequence,
        layout=scene_layout.name() if placements is None else "diagnostic-only",
        installed_ids=[s["id"] for s in heads],inverted_ids=[s["id"] for s in heads if s["inverted"]],
        evidence_format=dict(retained="<u4 ray_index, <f4 range_m, column-major in angular order",
                             rows=len(grid[1]),columns=len(grid[0]),elevation_start_deg=config["fov_deg"]["elevation"][0],
                             range_m=config["range_m"],angular_vectors_rad=["full_azimuth","full_elevation"],navigation_index_stride=INDEX_STRIDE,full_support="evidence/mobile_support.npz"),
        limitations=config["restrictions"]+["Timing, installed noise and beam footprint unverified",
            "Pose estimation and navigation indexes subsample measured rays only. Full native acquisition."],
        acquisition_wall_s=round(elapsed,3),processing_wall_s=round(time.monotonic()-start,3))
    (out/"run.json").write_text(json.dumps(report,indent=2,allow_nan=False),encoding="utf8")
    progress(f"Fixed native stage complete, {count:,} points")
    return report



def finish_capture(out):
    # A paused capture may only be sealed by the same installation, before processing.
    from .runner import read_json, fixed_files, digest
    from .engine_registration import Estimate
    from .engine import profile_settings
    out=Path(out).resolve()
    config=hardware.sensor_config()
    grid,acq=profile_settings(config,"1/1")
    metadata=read_json(out/"acquired.json")
    if metadata["layout"]!=scene_layout.name() or (out/"run.json").exists():
        raise ValueError("Select the matching unprocessed layout")
    heads=scene_layout.stations()
    stations=[]
    for item in heads:
        sid=item["id"]
        path=f"evidence/S{sid:02}.npz"
        with np.load(out/path,allow_pickle=False) as z:
            pose=estimate(Observation(z["azimuth"],z["elevation"],z["ranges"]))
            np.testing.assert_allclose(pose.origin,z["origin"],rtol=0,atol=1e-10)
            np.testing.assert_allclose(pose.rotation,z["rotation"],rtol=0,atol=1e-10)
        assert (out/".measured"/f"S{sid:02}.ranges").stat().st_size==4*acq["rays_per_station"]
        stations.append((sid,pose,metadata["valid"][str(sid)],path))
    report=finalize(out,stations,grid,acq,heads,config,metadata["acquisition_wall_s"],print,None,42017,0)
    manifest=dict(profile="1/1",fixed_processing_wall_s=report["processing_wall_s"],
                  sha256={name:digest(out/name) for name in fixed_files("1/1",report["installed_ids"])})
    temp=out/"fixed-stage.tmp"
    temp.write_text(json.dumps(manifest,indent=2),encoding="utf8")
    temp.replace(out/"fixed-stage.json")
    print("Verified and sealed",out,flush=True)
