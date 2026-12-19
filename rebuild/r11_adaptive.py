"""Scalable measured-only adaptive ranking and logical-stage resource scheduling."""
import math
from pathlib import Path
import shutil
import numpy as np

from .r08_capture import IDS,require,digest
from .r10_evidence import take_xyz,read
from .r10_detail import neighborhoods,COARSE_SECONDS,DETAIL_SECONDS
from .r09_density_probe import support
from .r09_detail_campaign_refine import rectangle
from .r09_detail_plan import WIDTH,PITCH,COLS,ROWS,disjoint
from .r10_dense_detail_plan import cell_keys,prefilter,pick_anchors,select_windows,SMALL
from .r10_power import remaining
from .r10_native_capture import FLOOR,PRIMARY_SPARE,pack_items


def measured_patches(manifest,sample,rows):
    """Same measured full-stride patch statistics as the sensor team's reader."""
    cells={};sources={}
    for span in manifest['spans']:
        i0,i1=np.searchsorted(rows,[span['offset'],span['offset']+span['points']])
        sid=span['id']
        for start in range(i0,i1,150000):
            p=sample[start:min(i1,start+150000)].astype(float)
            keys,first,inv,count=np.unique(cell_keys(p),return_index=True,return_inverse=True,return_counts=True)
            xyz=[p[:,k] for k in range(3)]
            values=np.column_stack((count,*[np.bincount(inv,weights=x) for x in xyz],
                *[np.bincount(inv,weights=xyz[i]*xyz[j]) for i,j in ((0,0),(0,1),(0,2),(1,1),(1,2),(2,2))]))
            for k,idx,v in zip(keys,first,values,strict=True):
                k=int(k);row=int(rows[start+idx])
                if k not in cells:cells[k]=v.copy();sources[k]={}
                else:cells[k]+=v
                entry=sources[k].get(sid)
                if entry is None:sources[k][sid]=[v[:4].copy(),row,p[idx].copy()]
                else:entry[0]+=v[:4]
    return cells,sources


def plan(manifest,sample,rows,logical_windows=96,anchor_count=4096,progress=print):
    require(1<=logical_windows<=384 and 128<=anchor_count<=8192,'Invalid bounded logical adaptive planning size')
    cells,sources=measured_patches(manifest,sample,rows)
    models={s['id']:s for s in manifest['stations']}
    candidates,unresolved=prefilter(cells,sources,models)
    patch_count=len(cells);del cells,sources
    previous={}
    for d in manifest['details']:
        root=Path(d['root']);path=root/'plan.json';receipt=root/'result.json'
        require(digest(receipt)==d['result_sha256'] and digest(path)==read(receipt)['plan_sha256'],
            'Changed earlier measured adaptive plan')
        for row in read(path).get('diagnostics',[]):
            if 'patch_key' in row:previous[row['patch_key']]=(row['status']=='measured planar support proxy' and row.get('max_nearest_m',0)>.003)
    prior={c['row']:previous[c['key']] for c in candidates if c['key'] in previous}
    picked=pick_anchors(candidates,anchor_count,prior)
    centers=take_xyz(manifest,[r['row'] for r in picked])
    np.testing.assert_array_equal(centers,np.asarray([r['anchor'] for r in picked],np.float32).reshape(-1,3))
    catalogue=[];diagnostics=[]
    prior_by_head={s:[p for p in manifest['spans'] if p['kind']=='window' and p['id']==s] for s in IDS}
    for start in range(0,len(picked),128):
        batch=centers[start:start+128]
        for i,(p,h,incomplete) in enumerate(neighborhoods(manifest,batch)):
            anchor=batch[i];source=picked[start+i];row=source['row']
            metric=support(anchor,p,h,incomplete,models)
            diagnostics.append(dict(row=row,anchor=anchor.tolist(),patch_key=source['key'],**metric))
            if (metric['status']!='measured planar support proxy' or metric['max_nearest_m']<=.003 or
                    (metric['cross_head_offset_m'] or 0)>.003):continue
            for sid in np.unique(h):
                if (h==sid).sum()<5:continue
                head=models[int(sid)];v=anchor-np.asarray(head['xyz']);d=np.linalg.norm(v)
                cos=abs(v@np.asarray(metric['normal']))/max(d,1e-9)
                if cos<.15:continue
                quality=1/(1+d*PITCH/(.003*cos));urgency=metric['native_density_urgency']+max(0.,metric['max_nearest_m']/.003-1)
                for width in (SMALL,WIDTH):
                    w=rectangle(anchor,head,width)
                    if w is None:continue
                    overlap=[s for s in prior_by_head[int(sid)] if not disjoint(w,s['window'])]
                    catalogue.append(dict(sid=int(sid),row=row,anchor=anchor.tolist(),window=w,window_cells=width**2,
                        metric=metric,quality=float(quality),urgency=float(urgency),reobserve=bool(overlap),
                        previous_overlap_count=len(overlap)))
        progress(f'R11 native confirmed anchors {min(start+128,len(picked))}/{len(picked)}; candidates {len(catalogue)}')
    selected,used=select_windows(catalogue,logical_windows)
    return dict(grid=[COLS,ROWS],windows=selected,diagnostics=diagnostics,anchors=len(picked),
        candidate_count=len(catalogue),measured_patch_count=patch_count,unresolved_patches=unresolved,
        unique_deficient_anchors=len(used),logical_window_limit=logical_windows,
        window_profiles=[SMALL,WIDTH],planning='All measured stride rows binned at 0.20 m; native neighborhood confirmation and priority per ray')


def allocation(selection,ledger,allocation_windows,folder,*,free_bytes=None,allocator=None):
    """Freeze a ranked stage within existing physical and initial storage allowances."""
    free=shutil.disk_usage(folder).free if free_bytes is None else free_bytes
    budget=free-FLOOR-PRIMARY_SPARE
    primary=allocator.job.parent if allocator else 'primary'
    rooms=allocator.room() if allocator else {primary:budget}
    nav=allocator.nav_allowance if allocator else 5028*2025*4
    power=ledger['profile'];scale=power['timing_factor']
    seconds={s:0. for s in IDS};heads=set();selected=[]
    for candidate in selection['windows']:
        sid=candidate['sid'];cells=candidate['window_cells']
        seconds_next=seconds[sid]+DETAIL_SECONDS*cells/WIDTH**2
        duration=power['stage_overhead_s']+scale*(COARSE_SECONDS+seconds_next)
        if duration>remaining(ledger,sid):continue
        new_heads=heads|{sid}
        # Coarse measurement files may coexist, plus the next small allocation,
        # with a 100 MB allowance for plan/results and volume fluctuation.
        first=[*selected[:allocation_windows],candidate][:allocation_windows]
        current=dict(rooms);current[primary]-=len(new_heads)*nav+100_000_000
        if current[primary]<0 or pack_items(current,[w['window_cells']*8+1_000_000 for w in first],primary) is None:continue
        selected.append(candidate);heads=new_heads;seconds[sid]=seconds_next
    counts={s:sum(w['sid']==s for w in selected) for s in heads}
    return dict(selection,windows=selected,per_head_windows=counts,allocation_windows=allocation_windows,
        proposed_windows=len(selection['windows']),power_storage_pruned_windows=len(selection['windows'])-len(selected),
        initial_guard_bytes=budget)
