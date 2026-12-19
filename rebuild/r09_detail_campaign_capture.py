"""Bounded official MJWarp campaign continuation with fresh measured native noise."""
import argparse
import hashlib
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
from .r08_fixed import transform
from .r08_p40_strict import FixedScene,MapFilter
from .r08_strict_capture import prepare,guard,identity
from .r09_detail_capture import coarse,sample,filter_rectangle,COARSE_COLS,COARSE_ROWS
from .r09_detail_plan import WIDTH,COLS,ROWS,disjoint
from .r09_detail_campaign import campaign
from research.industrial.p40_gst_checks import keep_measured


def window_capture(scene,filt,setup,cfg,window,estimate,heads,margin,tables,folder,i,sequence):
    sid=setup[0]
    pose,fit,nav=estimate
    c0,c1,r0,r1=window
    height=r1-r0
    filename=f'adaptive-{i:03}-S{sid:02}.bin'
    raw=hashlib.sha256()
    xyz=hashlib.sha256()
    valid=count=0
    before=scene.total
    map_before=filt.map.total
    tick=time.monotonic()
    with (folder/filename).open('xb') as stream:
        for c in range(c0,c1,128):
            end=min(c+128,c1)
            guard(folder,128*height*8+1_000_000)
            rect=[c,end,r0,r1]
            block=sample(scene,setup,cfg,rect,(COLS,ROWS),sequence)
            valid+=int(np.count_nonzero(block>0))
            chosen=filter_rectangle(filt,pose,rect,block)
            if not len(chosen):
                continue
            rec=np.empty(len(chosen),native.EVIDENCE)
            cc,rr=np.divmod(chosen,height)
            rec['ray_index']=(c+cc)*ROWS+r0+rr
            rec['range_m']=block.ravel()[chosen]
            points=native.project(tables,rec['ray_index'],rec['range_m'],pose)
            keep=keep_measured(points,heads,margin)
            rec=rec[keep]
            points=transform(points[keep],fit)
            raw.update(rec)
            xyz.update(points)
            require(stream.write(rec)==rec.nbytes,'Short detail file write')
            count+=len(rec)
    rays=(c1-c0)*height
    require(scene.total-before==rays==filt.map.total-map_before,'Incomplete native rectangle')
    require(digest(folder/filename)==raw.hexdigest(),'Changed retained detail')
    return dict(branch='adaptive',id=sid,window_id=i,window=window,rays=rays,
                points=count,valid=valid,raw=filename,raw_sha256=raw.hexdigest(),
                xyz_sha256=xyz.hexdigest(),evidence=nav,fit=fit,xyz=pose.origin.tolist(),
                rotation=pose.rotation.tolist(),noise_sequence=sequence,wall_s=time.monotonic()-tick)


def run(source,fixed,initial,prior_stages,plan_path,out,lease_s=170,max_windows=96):
    source=source.resolve(strict=True)
    fixed=fixed.resolve(strict=True)
    initial=initial.resolve(strict=True)
    prior_stages=[p.resolve(strict=True) for p in prior_stages]
    out=out.resolve()
    plan=json.loads(plan_path.read_bytes())
    earlier,manifests=campaign(fixed,initial,prior_stages)
    report=load(fixed)
    first=json.loads((initial/'result.json').read_bytes())
    require(plan['campaign']==manifests and plan['baseline_sha256']==digest(fixed/'run.json'),
            'Changed frozen campaign plan')
    require(first['source_sha256']==digest(source) and first['build_hashes']==identity(),'Changed scene source')
    windows=plan['windows']
    require(max_windows in (96,384) and 1<=len(windows)<=max_windows and plan['native_grid']==[COLS,ROWS] and
            plan['window_cells']==WIDTH**2 and 30<=lease_s<=170,'Unbounded campaign lease')
    if max_windows==384:
        require(all(w.get('window_cells')==895**2 for w in windows) and
                sum(w['window_cells'] for w in windows)<=384*895**2,
                'Expanded lease is limited to full-native 4 degree rectangles')
    for i,w in enumerate(windows):
        sid=w['sid']
        c0,c1,r0,r1=w['window']
        width=c1-c0
        require(width in (WIDTH,895) and width==r1-r0 and
                w.get('window_cells',WIDTH**2)==width**2 and
                0<=c0<c1<=COLS and 0<=r0<r1<=ROWS,'Invalid native window')
        require(all(p['sid']!=sid or disjoint(p['window'],w['window']) for p in windows[:i]),'Overlapping new windows')
        overlap=sum(r['id']==sid and not disjoint(r['window'],w['window']) for _,r,_ in earlier)
        require(overlap==w['previous_overlap_count'] and bool(overlap)==w['reobserve'] and
                w['metric']['max_nearest_m']>.003,'Unjustified repeat')
        np.testing.assert_array_equal(take_xyz(fixed,[w['row']])[0],np.array(w['anchor'],dtype='<f4'))
    require(out.drive.upper()=='C:' and out.parent.name=='GrayMatter-runs' and not out.exists(),
            'Use an exclusive authorized C output')
    guard(out.parent,3_300_000_000)
    out.mkdir()
    save(out/'plan.json',plan)
    started=time.monotonic()
    cfg,(az,el),meta,request,layout,model,seating=prepare(source)
    require(seating['verified'] and not seating['collisions'] and
            seating==json.loads((initial/'physics-seating.json').read_bytes()),'Changed fixture seating')
    save(out/'physics-seating.json',seating)
    wp.config.kernel_cache_dir=os.environ['WARP_CACHE_PATH']
    wp.init()
    scene=FixedScene(model)
    filt=MapFilter(native.model_from_meshes({'hangar':native.stl_bytes(native.HANGAR)}),az,el)
    setup={s[0]:s for s in layout}
    prior_cal={row['id']:(row,nav) for _,row,nav in earlier}
    sids=sorted({w['sid'] for w in windows})
    estimates={}
    calibration={}
    for sid in sids:
        if sid in prior_cal:
            row,nav=prior_cal[sid]
            require(digest(nav)==row['fit']['measurement_sha256'],'Changed reused survey')
            with np.load(nav,allow_pickle=False) as z:
                pose=SimpleNamespace(origin=z['origin'],rotation=z['rotation'],
                                      rms_m=float(row['fit']['holdout_abs_mm_before'][1])*.001)
            estimates[sid]=(pose,row['fit'],nav.name)
            calibration[sid]=dict(source='campaign',root=str(nav.parent))
        else:
            guard(out,50_000_000)
            estimates[sid]=coarse(scene,setup[sid],cfg,out,az,el)
            calibration[sid]=dict(source='stage',root=str(out))
        print('Calibration',sid,calibration[sid]['source'],flush=True)
    eyes=np.array([s['xyz'] for s in report['stations']])
    for i,s in enumerate(report['stations']):
        if s['id'] in estimates:
            eyes[i]=estimates[s['id']][0].origin
    margin=max(first['measured_fixture_margin_m'],report['acquisition']['fixture_margin_m'],
               .005+3*max(e[0].rms_m for e in estimates.values()))
    tables=np.cos(az),np.sin(az),np.cos(el),np.sin(el)
    # New independent detail exposure stream, retaining the same physical bias.
    sequence=3+len(prior_stages)
    results=[]
    for i,w in enumerate(windows):
        if time.monotonic()-started>lease_s:
            break
        sid=w['sid']
        row=window_capture(scene,filt,setup[sid],cfg,w['window'],estimates[sid],eyes,margin,tables,out,i,sequence)
        row.update(calibration_source=calibration[sid]['source'],calibration_root=calibration[sid]['root'],
                   reobserve=w['reobserve'],
                   physical_detail_s_lower=3246*row['rays']/(COLS*ROWS),
                   physical_horizontal_allowance_s=3246*(w['window'][1]-w['window'][0])/COLS)
        results.append(row)
        save(out/f'adaptive-{i:03}-S{sid:02}.json',row)
        print(i,sid,row['rays'],row['points'],round(row['wall_s'],2),flush=True)
    require(digest(source)==first['source_sha256'] and request['source_hashes']==identity(),
            'Changed source during capture')
    hashes={p.name:digest(p) for p in out.iterdir() if p.is_file()}
    result=dict(engine='mujoco_warp.rays',grid=[COLS,ROWS],coarse_grid=[COARSE_COLS,COARSE_ROWS],
        max_windows=max_windows,lease_s=lease_s,
        coarse_rays=sum(v['source']=='stage' for v in calibration.values())*COARSE_COLS*COARSE_ROWS,
        points=results,calibration_sources=calibration,layout=LAYOUT,plan_sha256=digest(plan_path),
        source_sha256=first['source_sha256'],baseline_sha256=first['baseline_sha256'],
        prior_sha256=digest(initial/'result.json'),campaign_sha256=[m['sha256'] for m in manifests],
        noise_sequence=sequence,measured_fixture_margin_m=margin,build_hashes=request['source_hashes'],
        module_sha256=digest(Path(__file__)),sha256=hashes,planned_windows=len(windows),
        status='complete' if len(results)==len(windows) else 'bounded lease stop',
        wall_s=time.monotonic()-started,physical_detail_per_window_s_lower=3246*WIDTH**2/(COLS*ROWS),
        physical_coarse_s_estimate=58,physical_schedule='Same measured fixed setup, fresh exposure noise; separate engineering campaign.')
    save(out/'result.json',result)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('source','fixed','initial','plan','out'):
        p.add_argument(name,type=Path)
    p.add_argument('--prior-stage',action='append',type=Path,default=[])
    p.add_argument('--lease-s',type=float,default=170.)
    p.add_argument('--max-windows',type=int,choices=(96,384),default=96)
    a=p.parse_args()
    run(a.source,a.fixed,a.initial,a.prior_stage,a.plan,a.out,a.lease_s,a.max_windows)
