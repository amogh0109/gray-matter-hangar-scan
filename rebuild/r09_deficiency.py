"""Rank patches using native fixed measurement support, never evaluation geometry."""
import argparse
import json
from pathlib import Path
import shutil
import time
import numpy as np
from scipy.spatial import cKDTree
from .r08_capture import digest, save
from .r08_compact import load
from .r09_density_probe import probe
from .r09_plan import PATCH


def predicted(index, run):
    points=index['xyz']
    normals=index['normals']
    best=np.full(len(points),np.inf)
    for s in run['stations']:
        used=(index['sources']&(1<<(s['id']-1)))!=0
        delta=points[used]-np.array(s['xyz'])
        distance=np.linalg.norm(delta,axis=1)
        cosine=np.abs(np.einsum('ij,ij->i',delta,normals[used]))/np.maximum(distance,1e-6)
        spacing=distance*(2*np.pi/80555)/np.maximum(cosine,.08)
        best[used]=np.minimum(best[used],spacing)
    best[~np.isfinite(best)]=.03
    # In-plane neighbor sectors that have no measured adjacent patch.
    tree=cKDTree(points)
    frontier=np.zeros(len(points))
    for i,neighbors in enumerate(tree.query_ball_point(points,.36)):
        n=normals[i]
        if not np.linalg.norm(n)>.9:
            continue
        axis=np.eye(3)[np.argmin(abs(n))]
        x=np.cross(n,axis);x/=np.linalg.norm(x)
        y=np.cross(n,x)
        q=points[neighbors]-points[i]
        d=np.column_stack((q@x,q@y))
        valid=(np.linalg.norm(d,axis=1)>.13)&(abs(q@n)<.10)
        sector=(np.floor((np.arctan2(d[valid,1],d[valid,0])+np.pi)/(np.pi/4)).astype(int))%8
        frontier[i]=1-len(np.unique(sector))/8
    score=(np.minimum(8,best/.003)+np.minimum(4,index['spacing_m']/.003)
           +2*frontier+.5*np.minimum(2,index['fit_m']/.003))
    return score,best,frontier


def shortlist(index, score, count):
    """Diverse spatial neighborhoods, high measured predicted spacing first."""
    order=np.argsort(-score,kind='stable')
    seen=set()
    selected=[]
    for i in order:
        if index['witness_count'][i]<4 or np.linalg.norm(index['normals'][i])<.9:
            continue
        tile=tuple(np.floor(index['xyz'][i]/1.5).astype(int))
        if tile not in seen:
            seen.add(tile)
            selected.append(int(i))
        if len(selected)>=count:
            break
    return selected


def prepare(fixed,source,out,count=48):
    if out.exists() or shutil.disk_usage(out.parent).free<(8<<30)+80_000_000:
        raise ValueError('Need fresh patch output and reserve')
    start=time.monotonic()
    run=load(fixed/'combined')
    receipt=json.loads((source/'preparation.json').read_bytes())
    if receipt['patch_sha256']!=digest(source/'mission.npz'):
        raise ValueError('Changed measured index')
    with np.load(source/'mission.npz',allow_pickle=False) as f:
        index=dict(f)
    score,spacing,frontier=predicted(index,run)
    ids=shortlist(index,score,count)
    # Include measured-only candidates found by the sensor workstream.
    prior=Path('F:/GrayMatter-runs/offline-audit/r09-registration/local-density01.json')
    row_index={int(row):i for i,row in enumerate(index['rows'])}
    if prior.is_file():
        records=json.loads(prior.read_bytes())['diagnostics']
        for r in sorted(records,key=lambda x:-x.get('q90_nearest_m',0))[:20]:
            i=row_index.get(r['row'])
            if i is not None and i not in ids:
                ids.append(i)
    first=probe(fixed/'combined',index['xyz'][ids])
    evidence=[dict(r,index=i,row=int(index['rows'][i])) for i,r in zip(ids,first,strict=True)]
    # Probe neighbors around spatially diverse verified sparse anchors.
    ordered=sorted(evidence,key=lambda r:-r.get('native_density_urgency',-1))
    tree=cKDTree(index['xyz'])
    additional=[]
    for r in ordered[:12]:
        if r.get('q90_nearest_m',0)<=.003:
            continue
        near=tree.query_ball_point(index['xyz'][r['index']],.64)
        ranked=sorted(near,key=lambda i:-score[i])
        for i in ranked[:8]:
            if i not in ids and i not in additional:
                additional.append(i)
                if len(additional)>=40:
                    break
        if len(additional)>=40:
            break
    if additional:
        results=probe(fixed/'combined',index['xyz'][additional])
        evidence.extend(dict(r,index=i,row=int(index['rows'][i])) for i,r in zip(additional,results,strict=True))
    index['predicted_major_spacing_m']=spacing
    index['tangent_frontier']=frontier
    index['priority']=.05+score*.025
    index['native_support_q90_m']=np.full(len(score),np.nan,'f4')
    index['native_deficient']=np.zeros(len(score),bool)
    for r in evidence:
        i=r['index']
        if r.get('status')!='measured planar support proxy':
            continue
        q90=r['q90_nearest_m']
        index['native_support_q90_m'][i]=q90
        if q90>.003:
            index['native_deficient'][i]=True
            index['priority'][i]+=20+15*r['native_density_urgency']
        else:
            # Recorded dense neighborhood is a low-priority target.
            index['priority'][i]*=.2
    out.mkdir()
    np.savez(out/'mission.npz',**index)
    result=dict(receipt,patch_sha256=digest(out/'mission.npz'),deficiency_evidence=evidence,
                predicted_candidates=len(ids)+len(additional),deficiency_seconds=time.monotonic()-start,
                ranking='Native neighbor density from measured local tangent probes; incomplete windows are unknown')
    save(out/'preparation.json',result)
    print('Deficiency patches',len(evidence),'of',len(ids),'seconds',result['deficiency_seconds'],flush=True)
    print('Top',sorted(evidence,key=lambda r:-r.get('q90_nearest_m',0))[:8],flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for n in ('fixed','source','out'):
        p.add_argument(n,type=Path)
    p.add_argument('--count',type=int,default=48)
    a=p.parse_args()
    prepare(a.fixed,a.source,a.out,a.count)
