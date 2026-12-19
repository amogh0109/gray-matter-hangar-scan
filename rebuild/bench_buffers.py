"""Diagnostic only. No aircraft, PLY or score. Compare identical backend calls."""
from pathlib import Path
import hashlib
import json
import tempfile
import time
import numpy as np
from . import native_buffers,p40_trial,scene_layout
from .engine_scene import HANGAR,model_from_meshes,stl_bytes,rig
from .engine_registration import Estimate
from .native_sensor import Station,MapFilter


def benchmark(proof):
    cfg,(az,el),meta=p40_trial.settings()
    rows,columns=len(el),len(az)
    setup=rig(scene_layout.stations("trial-p40")[:1],42017)
    hangar={"hangar":stl_bytes(HANGAR)}
    model=model_from_meshes(hangar,p40_trial.provider("trial-p40").mjcf_parts(setup))
    sensor=Station(model,setup[0],cfg,42017)
    with np.load(proof/"evidence/S01.npz",allow_pickle=False) as z:
        pose=Estimate(z["origin"],z["rotation"],0.,0)
    filt=MapFilter(model_from_meshes(hangar),[pose],az,el)
    width=128
    starts=list(range(0,columns,width))[-8:]
    n=sum(rows*min(width,columns-k) for k in starts)
    times={"cells":n,"first_index":starts[0]*rows,"last_index":columns*rows-1}
    def acquire(two):
        if two:
            yield from native_buffers.exposures(sensor,starts,width,columns)
        else:
            for k in starts:
                yield k,sensor.sample(k,min(width,columns-k))
    def filter_data(two,src):
        src.seek(0)
        if two:
            yield from native_buffers.foreground(filt,pose,src,starts,width,columns,rows)
        else:
            for k in starts:
                d=np.fromfile(src,dtype="<f4",count=rows*min(width,columns-k)).reshape(-1,rows)
                yield k,d,filt.select(pose,k*rows,d)
    with tempfile.TemporaryFile(dir=proof.parent) as src:
        h=hashlib.sha256()
        for k,d in acquire(False):
            d.tofile(src)
            h.update(d)
        expected=h.digest()
        counts=[]
        for k,d,p in filter_data(False,src):
            counts.append((k,len(p),hashlib.sha256(p).digest()))
        for two in (True,False,False,True):
            key="double" if two else "serial"
            h=hashlib.sha256()
            start=time.perf_counter()
            for k,d in acquire(two):
                h.update(d)
            elapsed=time.perf_counter()-start
            assert h.digest()==expected
            start=time.perf_counter()
            observed=[(k,len(p),hashlib.sha256(p).digest()) for k,d,p in filter_data(two,src)]
            end=time.perf_counter()
            assert observed==counts
            times.setdefault(key,[]).append({"acquisition_and_hash":elapsed,"filter_and_hash":end-start})
    times.update(accepted=sum(v[1] for v in counts),same_ranges_and_selected_indices=True)
    return times


def retained_check(out):
    """Benchmark only. Refilter a bounded block of saved noisy rays, all other cells invalid."""
    from .native import EVIDENCE
    cfg,(az,el),meta=p40_trial.settings()
    width=128
    cols,rows=len(az),len(el)
    report=json.loads((out/"run.json").read_text())
    station=next(s for s in report["stations"] if s["id"]==4)
    with np.load(out/station["evidence"],allow_pickle=False) as z:
        pose=Estimate(z["origin"],z["rotation"],0.,0)
    filt=MapFilter(model_from_meshes({"hangar":stl_bytes(HANGAR)}),[pose],az,el)
    records=np.memmap(out/station["retained"],dtype=EVIDENCE,mode="r")
    idx=records["ray_index"]
    lower=np.searchsorted(idx,2**31+width*rows)
    first=int(idx[(lower+len(idx))//2])//rows//width*width
    starts=list(range(first,min(cols,first+8*width),width))
    assert first*rows>2**31
    with tempfile.TemporaryFile(dir=out.resolve().parent) as src:
        for c in starts:
            a,b=np.searchsorted(idx,[c*rows,min(c+width,cols)*rows])
            d=np.full((min(width,cols-c),rows),np.nan,dtype="<f4")
            d.ravel()[idx[a:b]-c*rows]=records["range_m"][a:b]
            d.tofile(src)
        def single():
            for c in starts:
                d=np.fromfile(src,dtype="<f4",count=rows*min(cols-c,width)).reshape(-1,rows)
                yield c,d,filt.select(pose,c*rows,d)
        times={"first_index":first*rows,"serial":[],"double":[]}
        base=None
        for two in (False,True,True,False,False,True):
            src.seek(0)
            t=time.perf_counter()
            seq=native_buffers.foreground(filt,pose,src,starts,width,cols,rows) if two else single()
            selected=[(k,len(p),hashlib.sha256(p).hexdigest()) for k,d,p in seq]
            times["double" if two else "serial"].append(time.perf_counter()-t)
            if base is None:
                base=selected
            assert selected==base and sum(item[1] for item in base)>0
    return dict(times,matched_points=sum(item[1] for item in base),same_indices=True)


if __name__=="__main__":
    import argparse
    cli=argparse.ArgumentParser()
    cli.add_argument("proof",type=Path)
    args=cli.parse_args()
    print(json.dumps(benchmark(args.proof),indent=2))
