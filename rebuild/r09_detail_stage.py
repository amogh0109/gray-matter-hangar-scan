"""Scalable measured-only detail planning and staged native P40 acquisition."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import time
from types import SimpleNamespace
import numpy as np
from . import r08_compact as compact
from .r08_capture import digest,save,require
from .r08_fixed import header,correct_pose,transform
from .r09_density_probe import neighborhoods,support,intervals,bounds
from .r09_detail_plan import window,disjoint,COLS,ROWS,WIDTH,PITCH


def stratified(fixed,sample,receipt,count):
    """One actual measured row per spatial cell, then deterministic strata."""
    saved=json.loads(receipt.read_bytes())
    run=compact.load(fixed)
    require(saved['fixed_sha256']==digest(fixed/'run.json') and
            saved['sample_sha256']==digest(sample),'Changed measured sample')
    n,stride=saved['sample_count'],saved['stride']
    require(n==(run['points']+stride-1)//stride,'Measured sample stride')
    mm=np.memmap(sample,dtype='<f4',mode='r',offset=len(header(n)),shape=(n,3))
    cells={}
    for start in range(0,n,250000):
        p=mm[start:start+250000]
        ij=np.floor((p+[40,36,0])/.65).astype(np.int32)
        keys=(ij[:,0].astype(np.int64)*10000+ij[:,1])*10000+ij[:,2]
        key,first=np.unique(keys,return_index=True)
        for k,j in zip(key,first):
            cells.setdefault(int(k),start+int(j))
    keys=np.array(sorted(cells))
    # Independent spatial strides over lexicographic whole measured cloud.
    take=np.linspace(0,len(keys)-1,min(count,len(keys)),dtype=int)
    ids=np.array([cells[int(keys[i])] for i in take],dtype=np.int64)
    anchors=mm[ids].copy()
    del mm
    rows=ids*stride
    np.testing.assert_array_equal(anchors,compact.take_xyz(fixed,rows))
    return rows,anchors,len(keys)


def previous_detail(prior,centers,data):
    """Include real retained earlier adaptive detail in the measured support query."""
    from . import native
    result=json.loads((prior/'result.json').read_bytes())
    for row in result['points']:
        if row['branch']!='target':
            continue
        path=prior/row['raw']
        require(digest(path)==row['raw_sha256'],'Changed previous detail measurement')
        nav=prior/row['evidence']
        require(digest(nav)==row['fit']['measurement_sha256'],'Changed earlier calibration')
        with np.load(nav,allow_pickle=False) as z:
            a,e=z['full_azimuth'],z['full_elevation']
            pose=SimpleNamespace(origin=z['origin'],rotation=z['rotation'])
        eye,R=correct_pose(pose.origin,pose.rotation,row['fit'])
        tables=np.cos(a),np.sin(a),np.cos(e),np.sin(e)
        mm=np.memmap(path,mode='r',dtype=native.EVIDENCE)
        groups=[]; owners=[]
        for k,center in enumerate(centers):
            q=intervals(center,eye,R,a,e,.027)
            if q is not None and len(q):
                groups.append(q)
                owners.extend([k]*len(q))
        if groups:
            owners=np.asarray(owners)
            ix=bounds(mm['ray_index'],np.concatenate(groups))
            for j in np.unique(owners):
                rec=[mm[l:h].copy() for l,h in ix[owners==j] if h>l]
                if rec:
                    xyz=transform(native.project(tables,np.concatenate(rec)['ray_index'],
                                  np.concatenate(rec)['range_m'],pose),row['fit'])
                    xyz=xyz[np.linalg.norm(xyz-centers[j],axis=1)<=.027]
                    p,s,incomplete=data[j]
                    data[j]=(np.concatenate((p,xyz)),np.r_[s,np.full(len(xyz),row['id'],np.int32)],incomplete)
        del mm
    return data


def plan(fixed,prior,sample,receipt,count=32,anchor_count=1536):
    if not 16<=count<=32 or not 128<=anchor_count<=4096:
        raise ValueError('Expected short staged budget')
    start=time.monotonic()
    report=compact.load(fixed)
    prev=json.loads((prior/'result.json').read_bytes())
    require(prev['baseline_sha256']==digest(fixed/'run.json'),'Changed previous fixed baseline')
    for name,h in prev['sha256'].items():
        require(digest(prior/name)==h,'Changed earlier detail evidence')
    earlier=[r for r in prev['points'] if r['branch']=='target']
    rows,centers,cell_count=stratified(fixed,sample,receipt,anchor_count)
    stations={s['id']:s for s in report['stations']}
    catalogue=[]
    diagnostic=[]
    for begin in range(0,len(centers),128):
        batch=centers[begin:begin+128]
        data=previous_detail(prior,batch,neighborhoods(fixed,batch))
        for i,(points,heads,incomplete) in enumerate(data):
            center=batch[i]
            row=int(rows[begin+i])
            metric=support(center,points,heads,incomplete,stations)
            diagnostic.append(dict(row=row,anchor=center.tolist(),**metric))
            if metric['status']!='measured planar support proxy' or metric['max_nearest_m']<=.003:
                continue
            if (metric['cross_head_offset_m'] or 0)>.003:
                # A calibration disagreement should be resolved separately.
                continue
            for sid in np.unique(heads):
                if np.sum(heads==sid)<5:
                    continue
                head=stations[int(sid)]
                w=window(center,head)
                if w is None or any(r['id']==sid and not disjoint(w,r['window']) for r in earlier):
                    continue
                ray=center-np.asarray(head['xyz'])
                r=float(np.linalg.norm(ray))
                cosine=abs(ray@np.asarray(metric['normal']))/r
                if cosine<.15:
                    continue
                quality=1/(1+r*PITCH/(.003*cosine))
                urgency=metric['native_density_urgency']+max(0.,metric['max_nearest_m']/.003-1)
                catalogue.append(dict(sid=int(sid),row=row,anchor=center.tolist(),window=w,
                    metric=metric,quality=float(quality),urgency=float(urgency)))
        print('measured anchor neighborhoods',min(begin+128,len(centers)),len(catalogue),flush=True)
    for c in catalogue:
        other=[p for p in catalogue if p['sid']==c['sid'] and
               abs(p['window'][0]-c['window'][0])<WIDTH//2 and
               abs(p['window'][2]-c['window'][2])<WIDTH//2]
        c['support']={int(p['row']):p['urgency']*p['quality'] for p in other}
    covered=set()
    chosen=[]
    while len(chosen)<count:
        valid=[c for c in catalogue if all(p['sid']!=c['sid'] or disjoint(p['window'],c['window']) for p in chosen)]
        if not valid:
            break
        best=max(valid,key=lambda c:(sum(v for r,v in c['support'].items() if r not in covered),
                                     -c['sid'],-c['row']))
        contribution={r:v for r,v in best['support'].items() if r not in covered}
        if not contribution:
            break
        covered.update(contribution)
        chosen.append({**{k:v for k,v in best.items() if k!='support'},
                       'priority_gain':sum(contribution.values()),
                       'distinct_deficient_anchors':list(contribution)})
    require(len(chosen)>0,'No distinct measurable windows in shortlist')
    return dict(baseline_sha256=digest(fixed/'run.json'),prior_sha256=digest(prior/'result.json'),
        native_grid=[COLS,ROWS],window_width=WIDTH,window_cells=WIDTH**2,windows=chosen,
        occupied_measured_cells=cell_count,anchors=len(rows),catalogue_count=len(catalogue),
        diagnostics=diagnostic,unique_deficient_anchors=len(covered),
        planning_wall_s=time.monotonic()-start)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('fixed',type=Path)
    p.add_argument('prior',type=Path)
    p.add_argument('sample',type=Path)
    p.add_argument('receipt',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('--windows',type=int,default=32)
    p.add_argument('--anchors',type=int,default=1536)
    a=p.parse_args()
    result=plan(a.fixed,a.prior,a.sample,a.receipt,a.windows,a.anchors)
    save(a.output,result)
    print('Frozen windows',len(result['windows']),'unique measured deficient anchors',result['unique_deficient_anchors'],flush=True)
