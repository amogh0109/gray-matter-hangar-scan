"""Measured-only adaptive P40 window planning and official native acquisition."""
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import time
import numpy as np
from .r08_capture import digest,save,require,IDS,LAYOUT
from .r09_density_probe import intervals,bounds,support
from .r09_detail_plan import window,disjoint,COLS,ROWS,WIDTH,PITCH
from . import r08_compact as compact
from .r10_evidence import read,take_xyz
from .r10_native_store import Records

FLOOR=8<<30
COARSE_SECONDS=58.
DETAIL_SECONDS=3246*WIDTH**2/(COLS*ROWS)
PEAK_W=95.
CAPACITY_WH=171.68


def neighborhoods(manifest,centers,radius=.027):
    clouds=[[] for _ in centers]
    heads=[[] for _ in centers]
    incomplete=np.zeros(len(centers),int)
    for span in manifest['spans']:
        root=Path(span.get('calibration_stage',span['stage']))
        with np.load(root/span['evidence'],allow_pickle=False) as z:
            a,e=z['full_azimuth'],z['full_elevation']
        eye,R=np.array(span['xyz']),np.array(span['rotation'])
        ranges=[]
        owners=[]
        selected=range(len(centers))
        if span['kind']=='window' and radius<=.028:
            from .r10_dense_detail_plan import possible_centers
            selected=np.flatnonzero(possible_centers(centers,eye,R,span['window']))
        for i in selected:
            center=centers[i]
            windows=intervals(center,eye,R,a,e,radius)
            if windows is None:
                incomplete[i]+=1
            elif len(windows):
                ranges.append(windows)
                owners.extend([i]*len(windows))
        if not ranges:
            continue
        owners=np.asarray(owners)
        intervals_all=np.concatenate(ranges)
        emit=compact._projection(root,span)
        with Records(span) as records:
            for j,rec in enumerate(records.grouped_windows(intervals_all,owners,len(centers))):
                if not len(rec):
                    continue
                xyz=emit(rec)
                xyz=xyz[np.linalg.norm(xyz-centers[j],axis=1)<=radius]
                if len(xyz):
                    clouds[j].append(xyz)
                    heads[j].append(np.full(len(xyz),span['id'],np.int32))
    return [(np.concatenate(p) if p else np.empty((0,3),'<f4'),
             np.concatenate(h) if h else np.empty(0,np.int32),int(n))
            for p,h,n in zip(clouds,heads,incomplete,strict=True)]


def anchors(sample,rows,count):
    # One real measured point per spatial cell; deterministic strata full-object.
    keys=np.floor((sample+[40,36,0])/.65).astype(np.int32)
    packed=(keys[:,0].astype(np.int64)*10000+keys[:,1])*10000+keys[:,2]
    _,first=np.unique(packed,return_index=True)
    pick=first[np.linspace(0,len(first)-1,min(count,len(first)),dtype=int)]
    return sample[pick],rows[pick]


def plan(manifest,sample,rows,window_count=32,anchor_count=1536,progress=print):
    require(window_count>0 and anchor_count>=128,'Invalid autonomous detail budget')
    centers,row_ids=anchors(sample,rows,anchor_count)
    np.testing.assert_array_equal(take_xyz(manifest,row_ids),centers)
    models={s['id']:s for s in manifest['stations']}
    candidates=[]
    diagnostics=[]
    for start in range(0,len(centers),128):
        batch=centers[start:start+128]
        for j,(p,h,n) in enumerate(neighborhoods(manifest,batch)):
            center=batch[j]
            row=int(row_ids[start+j])
            metric=support(center,p,h,n,models)
            diagnostics.append(dict(row=row,anchor=center.tolist(),**metric))
            if (metric['status']!='measured planar support proxy' or
                    max(metric['q90_nearest_m'],metric['max_nearest_m'])<=.003 or
                    (metric['cross_head_offset_m'] or 0)>.003):
                continue
            for sid in np.unique(h):
                if np.sum(h==sid)<5:
                    continue
                s=models[int(sid)]
                rect=window(center,s)
                if rect is None:
                    continue
                distance=np.linalg.norm(center-np.array(s['xyz']))
                normal=np.asarray(metric['normal'])
                incidence=abs((center-np.array(s['xyz']))@normal)/distance
                if incidence<.15:
                    continue
                quality=1/(1+distance*PITCH/(.003*incidence))
                urgency=metric['native_density_urgency']+.25*max(0,metric['max_nearest_m']/.003-1)
                candidates.append(dict(sid=int(sid),row=row,anchor=center.tolist(),window=rect,
                    score=urgency*quality,metric=metric))
        progress(f'Measured detail anchor neighborhoods {min(start+128,len(centers))}/{len(centers)}')
    chosen=[]
    covered=set()
    counts={}
    # One complete full survey must leave actual conservative battery allowance
    # for independent coarse pose measurements and native detail acquisition.
    from .r10_power import begin,stock,window_allowance
    ledger=manifest.get('power_ledger',begin(len(manifest['stages']),stock()))
    per_head={sid:window_allowance(ledger,sid,COARSE_SECONDS,DETAIL_SECONDS) for sid in IDS}
    for c in candidates:
        c['support']={p['row']:p['score'] for p in candidates if p['sid']==c['sid']
                      and abs(p['window'][0]-c['window'][0])<WIDTH//2
                      and abs(p['window'][2]-c['window'][2])<WIDTH//2}
    while len(chosen)<window_count:
        eligible=[c for c in candidates if counts.get(c['sid'],0)<per_head[c['sid']] and
                  all(p['sid']!=c['sid'] or disjoint(p['window'],c['window']) for p in chosen) and
                  all(p['kind']!='window' or p['id']!=c['sid'] or disjoint(p['window'],c['window'])
                      for p in manifest['spans'])]
        if not eligible:
            break
        c=max(eligible,key=lambda x:(sum(v for r,v in x['support'].items() if r not in covered),
                                    -x['sid'],-x['row']))
        unique={r:v for r,v in c['support'].items() if r not in covered}
        if not unique:
            break
        sid=c['sid']
        chosen.append(dict({k:v for k,v in c.items() if k!='support'},
                           distinct_deficient_rows=list(unique),priority_gain=sum(unique.values())))
        counts[sid]=counts.get(sid,0)+1
        covered.update(unique)
    power=ledger['profile']
    return dict(grid=[COLS,ROWS],windows=chosen,diagnostics=diagnostics,anchors=len(centers),
                candidate_count=len(candidates),per_head_windows=counts,
                energy_model=dict(model=power['model'],operating_w=power.get('operating_w',power['peak_w']),
                    usable_above_reserve_wh=power['capacity_wh'],scenario=power.get('scenario','maximum'),
                    timing_factor=power.get('timing_factor',1.),stage_overhead_s=power.get('stage_overhead_s',0.)),
                detail_window_seconds_lower=DETAIL_SECONDS,coarse_seconds_estimate=COARSE_SECONDS)


def stage_calibration(scene,setup,cfg,folder,az,el,sequence,physics_witness=None):
    """Independent coarse measurement for each fresh adaptive stage.

    The earlier comparative helper fixes coarse noise to sequence 3. Retain
    the same optical/noise/registration implementation, but avoid simulating
    identical coarse returns across repeated fresh stages on the same head.
    """
    from .r09_detail_capture import sample,COARSE_COLS,COARSE_ROWS,LOW
    from .r08_fixed import fit_station
    from . import native
    sid=setup[0]
    coarse_a=np.arange(COARSE_COLS)*math.tau/COARSE_COLS
    coarse_e=LOW+(np.arange(COARSE_ROWS)+.5)*math.tau/COARSE_COLS
    ranges=np.empty((COARSE_COLS,COARSE_ROWS),'<f4')
    before=scene.total
    for start in range(0,COARSE_COLS,128):
        end=min(start+128,COARSE_COLS)
        ranges[start:end]=sample(scene,setup,cfg,[start,end,0,COARSE_ROWS],(COARSE_COLS,COARSE_ROWS),sequence)
        if physics_witness is not None:physics_witness(scene)
    require(scene.total-before==COARSE_COLS*COARSE_ROWS,'Incomplete independent coarse scan')
    ranges[ranges<=0]=np.nan
    pose=native.estimate(native.Observation(coarse_a,coarse_e,ranges))
    path=folder/f'S{sid:02}.npz'
    with path.open('xb') as file:
        np.savez_compressed(file,origin=pose.origin,rotation=pose.rotation,azimuth=coarse_a,
            elevation=coarse_e,ranges=ranges,full_azimuth=az,full_elevation=el,noise_sequence=sequence)
    fit=fit_station(path)
    require(fit['accepted'],'Independent building calibration refused')
    return pose,fit,path.name


def capture(source,base_path,plan_path,out,progress=print,adapter=None,allocator=None):
    """New native windows only; no CPU ray acquisition or reuse of old returns."""
    from .r08_strict_mission import require_cuda
    from .r08_strict_capture import prepare,identity,guard
    from .r08_p40_strict import FixedScene,MapFilter
    from .r09_detail_capture import scan_window,COARSE_COLS,COARSE_ROWS
    from . import native
    require_cuda()
    base=read(base_path)
    sequence=1000+len(base['details'])
    selection=read(plan_path)
    windows=selection['windows']
    if not windows:
        return None
    require(digest(source)==base['upload_sha256'],'Changed upload')
    require(not out.exists(),'Use exclusive adaptive stage directory')
    head_count={}
    for i,w in enumerate(windows):
        c0,c1,r0,r1=w['window']
        widths=(895,WIDTH) if adapter else (WIDTH,)
        require(c1-c0==r1-r0 and c1-c0 in widths and 0<=c0<c1<=COLS and 0<=r0<r1<=ROWS,
                'Unexpected native grid rectangle')
        require(not adapter or w['window_cells']==(c1-c0)*(r1-r0),'Changed native window cell count')
        require(w['sid'] in IDS and all(w['sid']!=p['sid'] or disjoint(w['window'],p['window'])
                for p in windows[:i]),'Repeated or unknown detail window')
        if adapter:
            overlap=[p for p in base['spans'] if p['kind']=='window' and p['id']==w['sid'] and not disjoint(p['window'],w['window'])]
            require(not overlap or w.get('reobserve') and all(p.get('noise_sequence')!=2000+len(base['details']) for p in overlap),
                    'Unjustified or duplicated native reobservation')
        np.testing.assert_array_equal(take_xyz(base,[w['row']])[0],np.array(w['anchor'],'<f4'))
        head_count[w['sid']]=head_count.get(w['sid'],0)+1
    from .r10_power import begin,stock,debit,stage_seconds
    prior=base.get('power_ledger') or begin(len(base['stages']),stock())
    ledger=debit(prior,windows,COARSE_SECONDS,DETAIL_SECONDS)
    duration=(ledger['elapsed_s']-prior['elapsed_s'] if adapter else
              stage_seconds(prior['profile'],COARSE_SECONDS,DETAIL_SECONDS,max(head_count.values())))
    from .r10_native_capture import PRIMARY_SPARE,pack_items
    micro=selection.get('allocation_windows',len(windows)) if adapter else len(windows)
    needed=sum(w.get('window_cells',WIDTH**2)*8 for w in windows[:micro])+len(head_count)*COARSE_COLS*COARSE_ROWS*4+100_000_000
    if adapter:
        rooms=allocator.room();primary=allocator.job.parent
        rooms[primary]-=len(head_count)*allocator.nav_allowance+100_000_000
        require(rooms[primary]>=0 and pack_items(rooms,[w['window_cells']*8+1_000_000 for w in windows[:micro]],primary,allocator.head_allowance) is not None,
                'Insufficient per-volume logical-stage calibration and first tile allocation')
    else:require(shutil.disk_usage(out.parent).free>=FLOOR+needed,'Insufficient native window capacity')
    out.mkdir()
    if adapter:save(out/'proposed-plan.json',selection)
    else:save(out/'plan.json',selection)
    cfg,(az,el),meta,request,layout,model,seating=(adapter.prepare(source) if adapter else prepare(source))
    require(request['source_hashes']==base['build_hashes'],'Changed fixed physical scene before adaptive capture')
    require(seating['verified'] and not seating['collisions'],'Fixture clearance')
    save(out/'physics-seating.json',seating)
    scene=FixedScene(model)
    filt=MapFilter(native.model_from_meshes({'hangar':native.stl_bytes(native.HANGAR)}),az,el)
    setup={s[0]:s for s in layout}
    estimates={}
    for sid in sorted(head_count):
        if adapter:allocator.guard(out,allocator.nav_allowance)
        else:guard(out,50_000_000)
        estimates[sid]=stage_calibration(scene,setup[sid],cfg,out,az,el,sequence)
        progress(f'Independent coarse pose survey S{sid:02}')
    eyes=np.array([estimates[s['id']][0].origin if s['id'] in estimates else s['xyz']
                   for s in base['stations']])
    rotations=np.array([estimates[s['id']][0].rotation if s['id'] in estimates else s['rotation']
                        for s in base['stations']])
    margin=max(base['acquisition']['fixture_margin_m'],.005+3*max(v[0].rms_m for v in estimates.values()))
    tables=np.cos(az),np.sin(az),np.cos(el),np.sin(el)
    results=[]
    status='complete'
    for i,w in enumerate(windows):
        sid=w['sid']
        if adapter and i%micro==0:
            rooms=allocator.room();rooms[primary]-=100_000_000
            if rooms[primary]<0 or pack_items(rooms,[v['window_cells']*8+1_000_000 for v in windows[i:i+micro]],primary,allocator.head_allowance) is None:
                status='partial-storage-hold';break
        args=(scene,filt,setup[sid],cfg,w['window'],estimates[sid],eyes,margin,tables,out,f'target-{i:03d}')
        if adapter:
            try:destination=allocator.tile(out,w['window_cells']*8+1_000_000)
            except ValueError:status='partial-storage-hold';break
            record=adapter.scan_window(*args,estimated_rotations=rotations,sequence=2000+len(base['details']),
                compressed=True,storage_folder=destination,allocator=allocator)
        else:record=scan_window(*args)
        record['branch']='target'
        if adapter:record['reobserve']=w.get('reobserve',False)
        results.append(record)
        save(out/f'window-{i:03d}.json',record)
        progress(f"Native detail {i+1}/{len(windows)} S{sid:02} {record['points']:,} measured rows")
    if adapter:
        executed=windows[:len(results)]
        save(out/'plan.json',dict(selection,windows=executed,per_head_windows={s:sum(w['sid']==s for w in executed) for s in head_count},
            executed_prefix_length=len(executed),proposed_plan_sha256=digest(out/'proposed-plan.json'),status=status))
        ledger=debit(prior,executed,COARSE_SECONDS,DETAIL_SECONDS,coarse_heads=head_count)
        duration=ledger['elapsed_s']-prior['elapsed_s']
    hashes={p.name:digest(p) for p in out.iterdir() if p.is_file()}
    external={}
    if adapter:
        for row in results:
            path=Path(row['raw_path']);index=Path(row['record_index'])
            if path.parent!=out:
                external[row['raw']]=dict(path=str(path),index=str(index),encoded_sha256=row['encoded_sha256'],
                                           record_index_sha256=row['record_index_sha256'])
    result=dict(engine='mujoco_warp.rays',grid=[COLS,ROWS],coarse_grid=[COARSE_COLS,COARSE_ROWS],
        coarse_rays=len(estimates)*COARSE_COLS*COARSE_ROWS,points=results,layout=LAYOUT,
        campaign_sha256=[d['result_sha256'] for d in base['details']],coarse_noise_sequence=sequence,
        plan_sha256=digest(out/'plan.json'),source_sha256=digest(source),measured_fixture_margin_m=margin,
        baseline_sha256=digest(base_path),build_hashes=adapter.identity() if adapter else identity(),sha256=hashes,
        physical_detail_per_window_s_lower=DETAIL_SECONDS,physical_coarse_s_estimate=COARSE_SECONDS,
        modeled_added_duration_s=duration,power_ledger=ledger,
        limitations=['Window timing is an engineering raster-fraction estimate; physical API and timing unverified'])
    if adapter:
        result.update(hardware_profile=request['hardware_profile'],physical_layout_sha256=request['physical_layout_sha256'],
                      layout_variant=request['layout_variant'],coarse_heads=list(sorted(head_count)),status=status,
                      proposed_plan_sha256=digest(out/'proposed-plan.json'),external_payloads=external)
    require(result['build_hashes']==request['source_hashes'],'Physical source changed during adaptive capture')
    save(out/'result.json',result)
    return result
