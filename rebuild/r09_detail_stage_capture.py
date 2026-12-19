"""Continue the sealed R09 adaptive window experiment without replacing evidence."""
import argparse
import json
import os
from pathlib import Path
import time
from types import SimpleNamespace
import numpy as np
import warp as wp
from . import native
from .r08_capture import require,digest,save,LAYOUT
from .r08_compact import load,take_xyz
from .r08_p40_strict import FixedScene,MapFilter
from .r08_strict_capture import prepare,guard,identity
from .r09_detail_capture import coarse,scan_window,cast,COARSE_COLS,COARSE_ROWS
from .r09_detail_plan import WIDTH,COLS,ROWS,disjoint


def run(source,fixed,prior,plan_path,out):
    source=source.resolve(strict=True)
    fixed=fixed.resolve(strict=True)
    prior=prior.resolve(strict=True)
    out=out.resolve()
    old=json.loads((prior/'result.json').read_bytes())
    plan=json.loads(plan_path.read_bytes())
    report=load(fixed)
    require(plan['baseline_sha256']==old['baseline_sha256']==digest(fixed/'run.json') and
            plan['prior_sha256']==digest(prior/'result.json'),'Changed prior measurement')
    require(old['source_sha256']==digest(source) and old['build_hashes']==identity(),'Changed physical input')
    for name,h in old['sha256'].items():
        require(digest(prior/name)==h,'Changed earlier artifact')
    windows=plan['windows']
    require(1<=len(windows)<=32 and plan['window_cells']==WIDTH**2 and
            plan['native_grid']==[COLS,ROWS],'Unbounded stage')
    previous=[r for r in old['points'] if r['branch']=='target']
    for i,w in enumerate(windows):
        sid=w['sid']
        c0,c1,r0,r1=w['window']
        require(c1-c0==r1-r0==WIDTH and 0<=c0<c1<=COLS and 0<=r0<r1<=ROWS,'Invalid window')
        require(all((p.get('id',p.get('sid'))!=sid or disjoint(p['window'],w['window']))
                    for p in [*previous,*windows[:i]]),'Overlapping native windows in stage')
        np.testing.assert_array_equal(take_xyz(fixed,[w['row']])[0],np.array(w['anchor'],dtype='<f4'))
    require(out.drive.upper()=='C:' and out.parent.name=='GrayMatter-runs' and not out.exists(),
            'Use exclusive authorized C output')
    guard(out.parent,2_000_000_000)
    out.mkdir()
    save(out/'plan.json',plan)
    started=time.monotonic()
    cfg,(az,el),meta,request,layout,model,seating=prepare(source)
    require(seating['verified'] and not seating['collisions'] and
            seating==json.loads((prior/'physics-seating.json').read_bytes()),'Changed fixture seating')
    save(out/'physics-seating.json',seating)
    wp.config.kernel_cache_dir=os.environ['WARP_CACHE_PATH']
    wp.init()
    scene=FixedScene(model)
    filt=MapFilter(native.model_from_meshes({'hangar':native.stl_bytes(native.HANGAR)}),az,el)
    setup={s[0]:s for s in layout}
    # No duplicate coarse scans for unchanged, already surveyed heads.
    prior_calibration={r['id']:r for r in previous}
    sids=sorted({w['sid'] for w in windows})
    estimates={}
    origins={}
    for sid in sids:
        if sid in prior_calibration:
            row=prior_calibration[sid]
            path=prior/row['evidence']
            require(digest(path)==row['fit']['measurement_sha256'],'Changed reused survey')
            with np.load(path,allow_pickle=False) as z:
                pose=SimpleNamespace(origin=z['origin'],rotation=z['rotation'],
                    rms_m=float(row['fit']['holdout_abs_mm_before'][1])*.001)
            estimates[sid]=(pose,row['fit'],row['evidence'])
            origins[sid]='prior'
        else:
            guard(out,50_000_000)
            estimates[sid]=coarse(scene,setup[sid],cfg,out,az,el)
            origins[sid]='stage'
        print('Calibration',sid,origins[sid],flush=True)
    eyes=np.array([s['xyz'] for s in report['stations']])
    for i,s in enumerate(report['stations']):
        if s['id'] in estimates:
            eyes[i]=estimates[s['id']][0].origin
    margin=max(old['measured_fixture_margin_m'],report['acquisition']['fixture_margin_m'],
               .005+3*max(e[0].rms_m for e in estimates.values()))
    tables=np.cos(az),np.sin(az),np.cos(el),np.sin(el)
    results=[]
    for i,w in enumerate(windows):
        sid=w['sid']
        row=scan_window(scene,filt,setup[sid],cfg,w['window'],estimates[sid],eyes,margin,tables,out,f'adaptive-{i:02}')
        row.update(window_id=i,calibration_source=origins[sid])
        results.append(row)
        save(out/f"adaptive-{i:02}-S{sid:02}.json",row)
        print(i,sid,row['rays'],row['points'],round(row['wall_s'],2),flush=True)
    require(digest(source)==old['source_sha256'] and request['source_hashes']==identity(),
            'Changed scene/source during stage')
    hashes={p.name:digest(p) for p in out.iterdir() if p.is_file()}
    result=dict(engine='mujoco_warp.rays',grid=[COLS,ROWS],coarse_grid=[COARSE_COLS,COARSE_ROWS],
                coarse_rays=sum(v=='stage' for v in origins.values())*COARSE_COLS*COARSE_ROWS,
                points=results,calibration_sources=origins,layout=LAYOUT,plan_sha256=digest(plan_path),
                source_sha256=old['source_sha256'],baseline_sha256=old['baseline_sha256'],
                prior_sha256=digest(prior/'result.json'),measured_fixture_margin_m=margin,
                module_sha256=digest(Path(__file__)),detail_module_sha256=old['module_sha256'],
                build_hashes=request['source_hashes'],sha256=hashes,wall_s=time.monotonic()-started,
                physical_detail_per_window_s_lower=3246*WIDTH**2/(COLS*ROWS),
                physical_coarse_s_estimate=58,physical_schedule='Same charged detail campaign, unchanged layout and disjoint native windows.')
    save(out/'result.json',result)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('source',type=Path)
    p.add_argument('fixed',type=Path)
    p.add_argument('prior',type=Path)
    p.add_argument('plan',type=Path)
    p.add_argument('out',type=Path)
    a=p.parse_args()
    run(a.source,a.fixed,a.prior,a.plan,a.out)
