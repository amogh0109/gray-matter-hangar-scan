"""Tiny conditional native P40 custom-aperture experiment, F-only storage."""
import argparse
import json
import os
from pathlib import Path
from types import SimpleNamespace
import time
import numpy as np
import warp as wp

from . import native
from .r08_capture import digest,require,save,LAYOUT
from .r08_compact import load,take_xyz
from .r08_p40_strict import FixedScene,MapFilter
from .r08_strict_capture import prepare,guard,identity
from .r09_detail_campaign import campaign
from .r09_detail_campaign_capture import window_capture
from .r09_detail_plan import COLS,ROWS,disjoint


def run(source,fixed,initial,stages,plan_path,out):
    source=source.resolve(strict=True);out=out.resolve();plan_path=plan_path.resolve(strict=True)
    require(out.drive.upper()=='F:' and out.parent.name=='r09-registration' and not out.exists(),
            'Use isolated F engineering output')
    plan=json.loads(plan_path.read_bytes()); prior,manifests=campaign(fixed,initial,stages)
    require(plan['campaign']==manifests and len(prior)==369 and plan['baseline_sha256']==digest(fixed/'run.json'),
            'Changed frozen measured source')
    arms={int(k):v for k,v in plan['branches'].items()}
    require(set(arms)=={896,448,224} and all(len(arms[k])==2*(896//k)**2 for k in arms),
            'Expected previously frozen equal-ray arms')
    budget=8*sum(w['window_cells'] for rows in arms.values() for w in rows)
    require(budget==38_535_168 and budget<=50_000_000,'Tiny experiment payload bound')
    # Reserve additional temporary CUDA/compiler IO capacity even though the
    # same previously compiled official native kernels are reused.
    guard(out.parent,budget+64_000_000)
    for k,windows in arms.items():
        for i,w in enumerate(windows):
            c0,c1,r0,r1=w['window'];sid=w['sid']
            require(c1-c0==r1-r0==k and w['window_cells']==k*k and
                    0<=c0<c1<=COLS and 0<=r0<r1<=ROWS,'Invalid conditional aperture')
            require(all(q['sid']!=sid or disjoint(q['window'],w['window']) for q in windows[:i]),'Redundant arm window')
            count=sum(r['id']==sid and not disjoint(r['window'],w['window']) for _,r,_ in prior)
            require(count==w['previous_overlap_count'] and bool(count)==w['reobserve'] and
                    w['metric']['max_nearest_m']>.003,'Missing measured persistent deficiency')
            np.testing.assert_array_equal(take_xyz(fixed,[w['row']])[0],np.asarray(w['anchor'],np.float32))
    first=json.loads((initial/'result.json').read_bytes()); original_hash=digest(source)
    require(original_hash==first['source_sha256'] and identity()==first['build_hashes'],'Changed physical source')
    start=time.monotonic()
    cfg,(az,el),meta,request,layout,model,seating=prepare(source)
    require(seating['verified'] and not seating['collisions'] and
            seating==json.loads((initial/'physics-seating.json').read_bytes()),'Fixture change')
    out.mkdir();save(out/'physics-seating.json',seating)
    save(out/'request.json',dict(plan_sha256=digest(plan_path),source_sha256=original_hash,
            baseline_sha256=first['baseline_sha256'],campaign_sha256=[m['sha256'] for m in manifests],
            build_hashes=request['source_hashes'],raw_ceiling_bytes=budget,
            qualification='Conditional engineering custom aperture. Exact firmware minimum, phase and seek timing unverified.'))
    wp.config.kernel_cache_dir=os.environ['WARP_CACHE_PATH'];wp.init();wp.set_device('cuda:0')
    scene=FixedScene(model)
    filt=MapFilter(native.model_from_meshes({'hangar':native.stl_bytes(native.HANGAR)}),az,el)
    setup={s[0]:s for s in layout}
    prior_cal={r['id']:(r,nav) for _,r,nav in prior}
    require(set(prior_cal)==set(setup),'No measured calibration for one or more heads')
    estimates={};cal_sources={}
    for sid,(row,nav) in prior_cal.items():
        require(digest(nav)==row['fit']['measurement_sha256'],'Changed prior survey')
        with np.load(nav,allow_pickle=False) as z:
            pose=SimpleNamespace(origin=z['origin'],rotation=z['rotation'],rms_m=float(row['fit']['holdout_abs_mm_before'][1])*.001)
        estimates[sid]=(pose,row['fit'],nav.name);cal_sources[sid]=str(nav.parent.resolve())
    report=load(fixed)
    eyes=np.array([estimates[r['id']][0].origin for r in report['stations']])
    margin=max(first['measured_fixture_margin_m'],report['acquisition']['fixture_margin_m'],
               .005+3*max(x[0].rms_m for x in estimates.values()))
    tables=np.cos(az),np.sin(az),np.cos(el),np.sin(el)
    results=[];last_sequence=max(r['noise_sequence'] for _,r,_ in prior)
    for arm_index,width in enumerate((896,448,224)):
        folder=out/str(width);folder.mkdir();rows=[]
        sequence=last_sequence+arm_index+1
        arm_tick=time.monotonic()
        for i,w in enumerate(arms[width]):
            require(time.monotonic()-start<90.,'Tiny engineering GPU lease ended')
            sid=w['sid']
            r=window_capture(scene,filt,setup[sid],cfg,w['window'],estimates[sid],eyes,margin,tables,folder,i,sequence)
            r.update(calibration_source='campaign',calibration_root=cal_sources[sid],reobserve=w['reobserve'],
                     physical_detail_s_lower=3246*w['window_cells']/(COLS*ROWS),
                     physical_horizontal_allowance_s=3246*width/COLS)
            rows.append(r);save(folder/f'row-{i:03}.json',r)
        hashes={p.name:digest(p) for p in folder.iterdir() if p.is_file()}
        arm=dict(width=width,engine='mujoco_warp.rays',sequence=sequence,points=rows,
                 rays=sum(r['rays'] for r in rows),retained=sum(r['points'] for r in rows),
                 wall_s=time.monotonic()-arm_tick,sha256=hashes)
        save(folder/'result.json',arm);results.append(dict(width=width,sha256=digest(folder/'result.json')))
        print(width,arm['rays'],arm['retained'],round(arm['wall_s'],3),flush=True)
    require(digest(source)==original_hash and identity()==request['source_hashes'],'Changed source during test')
    final=dict(status='complete',engine='mujoco_warp.rays',plan_sha256=digest(plan_path),source_sha256=original_hash,
               baseline_sha256=first['baseline_sha256'],campaign_sha256=[m['sha256'] for m in manifests],
               arms=results,wall_s=time.monotonic()-start,measured_fixture_margin_m=margin,layout=LAYOUT,
               request_sha256=digest(out/'request.json'),seating_sha256=digest(out/'physics-seating.json'),
               scene_source_hashes=request['source_hashes'],module_sha256=digest(Path(__file__)),
               qualification='Engineering contrast only; exact firmware minimum, phase and seek timing unverified.')
    save(out/'result.json',final);return final


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('source','fixed','initial','plan','out'):
        p.add_argument(k,type=Path)
    p.add_argument('--prior-stage',action='append',type=Path,default=[])
    a=p.parse_args();run(a.source,a.fixed,a.initial,a.prior_stage,a.plan,a.out)
