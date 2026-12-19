"""Single fresh native Leica P40 survey of the measured-ranked S04 layout."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import time

import numpy as np
import warp as wp

from . import native,p40_trial
from .r08_capture import digest,save,require,IDS,SEED
from .r08_fixed import fit_station,transform
from .r08_p40_strict import FixedScene,MapFilter,Station
from .r08_strict_capture import guard,identity,retain,WIDTH
from .r09_detail_capture import coarse,COARSE_COLS,COARSE_ROWS
from research.industrial import p40_gst
from research.industrial.p40_gst_checks import inspect_seating


def configuration(path):
    frozen=json.loads(path.read_bytes())
    row=frozen['variants'][0]
    require(row['rank']==1 and row['replaced']==4 and row['research_only'] and
            row['geometry_screen']['verified'] and row['geometry_screen']['seats']==45 and
            not row['geometry_screen']['unexpected_contacts'],'Candidate eligibility')
    baseline=path.parent.parent/'trial-p40-gst-r08.json'
    require(digest(baseline)==frozen['baseline_sha256'],'Changed baseline layout')
    original=json.loads(baseline.read_bytes())['stations']
    selected=row['stations']
    require(tuple(s['id'] for s in selected)==IDS and len(IDS)+5==20 and
            all(not s['inverted'] for s in selected) and
            [a['id'] for a,b in zip(original,selected,strict=True) if a!=b]==[4],
            'Unexpected physical arrangement')
    require(row['candidate_xyz']==next(s['xyz'] for s in selected if s['id']==4),'Candidate pose mismatch')
    return selected


def run(source,candidate,out):
    tick=time.monotonic()
    source=source.resolve(strict=True); candidate=candidate.resolve(strict=True); out=out.resolve()
    require(out.drive.upper()=='C:' and out.parent.name=='GrayMatter-runs' and not out.exists(),
            'Use isolated authorized output')
    guard(out.parent,1_800_000_000)
    sha=digest(candidate); input_sha=digest(source); build=identity()
    layout=configuration(candidate)
    cfg,(az,el),meta=p40_trial.settings()
    require(meta['peak_energy_bound_wh']<cfg['power']['capacity_wh'],'Fresh native head battery')
    rig=native.rig(layout,SEED)
    model=native.scene(source,rig,p40_gst)
    seats=inspect_seating(model,native.contacts(model))
    out.mkdir(); save(out/'physics-seating.json',seats)
    require(seats['verified'] and len(seats['planned_seating'])==45 and not seats['collisions'],
            'Changed installation fails collision/seating checks')
    save(out/'layout.json',dict(stations=layout,source_sha256=sha))
    wp.config.kernel_cache_dir=os.environ['WARP_CACHE_PATH']; wp.init(); wp.set_device('cuda:0')
    scene=FixedScene(model)
    filt=MapFilter(native.model_from_meshes({'hangar':native.stl_bytes(native.HANGAR)}),az,el)
    setups={r[0]:r for r in rig}
    # The moved head's registration taps are part of the full native exposure,
    # exactly recomputed and counted once. All other equipment centres come
    # from real independently simulated 12.5-mm coarse survey measurements.
    station=Station(scene,setups[4],cfg,SEED,0)
    nav=station.navigation()
    a,e=az[8::16],el[8::16]
    pose=native.estimate(native.Observation(a,e,nav))
    evidence=out/'S04.npz'
    with evidence.open('xb') as f:
        np.savez(f,origin=pose.origin,rotation=pose.rotation,azimuth=a,elevation=e,
                 ranges=nav,index_stride=16,full_azimuth=az,full_elevation=el)
    fit=fit_station(evidence)
    require(fit['accepted'],'Moved head measured registration refused')
    estimates={4:(pose,fit,evidence.name)}
    for sid,setup in setups.items():
        if sid!=4:
            guard(out,50_000_000)
            estimates[sid]=coarse(scene,setup,cfg,out,az,el)
        print(f'S{sid:02} measured pose ready',flush=True)
    heads=np.array([estimates[s][0].origin for s in IDS])
    margin=.005+3*max(estimates[s][0].rms_m for s in IDS)
    tables=np.cos(az),np.sin(az),np.cos(el),np.sin(el)
    raw=hashlib.sha256();xyz=hashlib.sha256()
    count=valid=taps=candidates=0; before=scene.total; filter_before=filt.map.total
    path=out/'S04.bin'
    with path.open('xb') as f:
        for c in range(0,len(az),WIDTH):
            guard(out,40_000_000)
            block=station.sample(c,min(WIDTH,len(az)-c))
            valid+=int(np.count_nonzero(block>0)); block[block<=0]=np.nan
            measured=block[8::16,8::16]
            require(np.array_equal(measured.view('u4'),nav[c//16:c//16+len(measured)].view('u4')),
                    'Changed-scene native tap mismatch')
            taps+=measured.size
            selected=filt.select(pose,c*len(el),block)
            candidates+=len(selected)
            rec,xyz_raw=retain(block,c,selected,tables,pose,heads,margin)
            if len(rec):
                corrected=transform(xyz_raw,fit)
                require(np.isfinite(corrected).all() and f.write(rec)==rec.nbytes,'Invalid output')
                raw.update(rec);xyz.update(corrected);count+=len(rec)
    rays=len(az)*len(el)
    require(taps==nav.size and scene.total-before==rays==filt.map.total-filter_before and
            digest(path)==raw.hexdigest(),'Incomplete native sweep')
    require(digest(candidate)==sha and digest(source)==input_sha and identity()==build,'Changed inputs')
    result=dict(engine='mujoco_warp.rays',model=cfg['model'],profile='1/1',rays=rays,sequence=0,
                source_sha256=input_sha,layout_sha256=sha,build_hashes=build,grid=[len(az),len(el)],
                coarse_other_heads_rays=(len(IDS)-1)*COARSE_COLS*COARSE_ROWS,
                nav_verified=taps,points=count,valid=valid,candidates=candidates,fit=fit,
                id=4,evidence=evidence.name,raw=path.name,raw_sha256=raw.hexdigest(),xyz_sha256=xyz.hexdigest(),
                estimated_stations=[dict(id=s,fit=estimates[s][1],evidence=estimates[s][2]) for s in IDS],
                margin_m=margin,physical_full_s=meta['sample_time_estimate_s'],physical_other_coarse_s=58,
                peak_full_wh=meta['peak_energy_bound_wh'],wall_s=time.monotonic()-tick,
                sha256={p.name:digest(p) for p in out.iterdir() if p.is_file()},status='complete')
    save(out/'result.json',result); print(json.dumps({k:result[k] for k in ('points','rays','wall_s')}),flush=True)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('source','candidate','out'):
        p.add_argument(name,type=Path)
    a=p.parse_args();run(a.source,a.candidate,a.out)
