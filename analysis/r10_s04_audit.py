"""Independent coverage and exact counterfactual recovery for relocated S04."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from scipy.spatial import cKDTree
from .r08_audit import check,read,sha,score_instance,se,REF,angles,project,corrected,WIRE
from .r09_detail_audit import detail
from rebuild import r08_compact as compact
from rebuild.r08_fixed import fit_station


def original_points(root,span):
    emit=compact._projection(root,span)
    raw=hashlib.sha256();xyz=hashlib.sha256();last=-1
    with compact.retained_path(root,span).open('rb') as f:
        for i in range(0,span['points'],se.BLOCK):
            n=min(se.BLOCK,span['points']-i)
            rec=np.fromfile(f,compact.EVIDENCE,count=n)
            ids=rec['ray_index']
            check(len(rec)==n and int(ids[0])>last and np.all(ids[1:]>ids[:-1]),'Invalid original record order')
            last=int(ids[-1]);raw.update(rec)
            p=emit(rec);xyz.update(p);yield p
        check(not f.read(1) and raw.hexdigest()==span['measured_sha256'] and
              xyz.hexdigest()==span['xyz_sha256'],'Original raw or XYZ digest changed')


def fresh_points(folder,record):
    check(record['status']=='complete' and record['source_sha256']==sha(REF) and
          record['engine']=='mujoco_warp.rays' and record['id']==4 and record['sequence']==0 and
          record['grid']==[80555,32446] and record['rays']==80555*32446,'Changed full native source')
    for name,h in record['sha256'].items():
        check(sha(folder/name)==h,'Changed new head measurement')
    seats=read(folder/'physics-seating.json')
    check(seats['verified'] and not seats['collisions'] and len(seats['planned_seating'])==45,'New fixture failed')
    for row in record['estimated_stations']:
        fit=fit_station(folder/row['evidence'])
        check(fit['accepted'] and row['fit']['accepted'] and
              fit['measurement_sha256']==row['fit']['measurement_sha256'] and
              fit.keys()==row['fit'].keys(),'Measured pose replay mismatch')
        for key,value in fit.items():
            if key!='measurement_sha256':
                np.testing.assert_allclose(value,row['fit'][key],rtol=1e-8,atol=1e-10,err_msg=key)
    nav=folder/record['evidence']; model=angles(nav)
    with np.load(nav,allow_pickle=False) as z:
        check(z['ranges'].size==record['nav_verified'],'Native navigation count mismatch')
    raw=hashlib.sha256();xyz=hashlib.sha256();last=-1
    with (folder/record['raw']).open('rb') as f:
        for i in range(0,record['points'],se.BLOCK):
            n=min(se.BLOCK,record['points']-i)
            rec=np.fromfile(f,WIRE,count=n);idx=rec['index'];r=rec['range']
            check(len(rec)==n and int(idx[0])>last and np.all(idx[1:]>idx[:-1]) and
                  int(idx[-1])<record['rays'] and ((r>=.4)&(r<=120.)).all(),'Invalid relocated native rows')
            last=int(idx[-1]);raw.update(rec)
            p=corrected(project(rec,model),record['fit']);xyz.update(p);yield p
        check(not f.read(1) and raw.hexdigest()==record['raw_sha256'] and
              xyz.hexdigest()==record['xyz_sha256'],'Relocated native digest mismatch')


def bits(score):
    return np.stack([score.best<=r/1000 for r in se.RADII])


def summary(template,mask,total,accepted,ss):
    result=dict(samples=template['samples'],seed=template['seed'],mesh_area_m2=template['mesh_area_m2'],
                coverage={},points=se.point_stats(total,accepted,ss))
    for radius,row in zip(se.RADII,mask):
        hits=int(row.sum())
        result['coverage'][f'{radius}mm']=dict(hits=hits,percent=hits/10000,
                   wilson_95_percent=se.evaluate.wilson_percent(hits,1_000_000))
    return result


class Recovery:
    """Restore only baseline hits that might depend on a removed head.

    Coverage candidate distance <= threshold implies distance to the source
    mesh <= 100 mm because every assessment sample lies on that same mesh.
    Thus a hit can be found directly from measured points without repeating
    the already independently verified per-point exclusion and RMS pass.
    """
    def __init__(self,surface,uncertain):
        self.surface=surface
        self.remaining=uncertain.copy()
        self.order=np.argsort(surface,axis=0)
        self.sorted=np.take_along_axis(surface,self.order,axis=0)

    def update(self,xyz):
        if not len(xyz):
            return
        p=xyz.astype(float,copy=False)
        lo=p.min(0)-.100001;hi=p.max(0)+.100001
        intervals=[]
        for axis in range(3):
            a,b=np.searchsorted(self.sorted[:,axis],[lo[axis],hi[axis]])
            intervals.append((int(b-a),axis,int(a),int(b)))
        _,axis,a,b=min(intervals)
        ix=self.order[a:b,axis]
        ix=ix[self.remaining[:,ix].any(0)]
        for j in range(3):
            if j!=axis:
                q=self.surface[ix,j];ix=ix[(q>=lo[j])&(q<=hi[j])]
        if len(ix):
            tree=cKDTree(p,compact_nodes=False,balanced_tree=False,leafsize=32)
            dist=tree.query(self.surface[ix],workers=1,distance_upper_bound=np.nextafter(.100,np.inf))[0]
            for row,r in enumerate(se.RADII):
                self.remaining[row,ix[dist<=r/1000]]=False


def nav_dir(row,root,roots):
    if row.get('calibration_source')=='prior':
        return roots[0]
    if row.get('calibration_source')=='campaign':
        path=Path(row['calibration_root']).resolve()
        check(path in [r.resolve() for r in roots],'Bad detail calibration root')
        return path
    return root


def run(fixed,alt,cache,cache_sha,roots,single_path,output):
    start=time.monotonic()
    check(sha(cache)==cache_sha,'Changed verified original union cache')
    with np.load(cache,allow_pickle=False) as z:
        meta=json.loads(str(z['metadata']));packed=z['bits']
    check(meta['campaign_sha256']==[sha(r/'result.json') for r in roots] and
          hashlib.sha256(packed).hexdigest()==meta['bits_sha256'],'Changed original campaign')
    base=np.unpackbits(packed,axis=1).astype(bool)
    template=meta['summary'];report=compact.load(fixed)
    spans=list(compact._spans(fixed,report))
    s=score_instance()
    removed=np.zeros_like(base); removed_total=removed_accepted=0;removed_ss=0.
    singles=[]
    for root,span in spans:
        if span['id']!=4:
            continue
        for p in original_points(root,span):
            s.update(p)
        singles.append(s.summary());removed|=bits(s)
        removed_total+=s.total;removed_accepted+=s.accepted;removed_ss+=s.sum_sq
        s.best.fill(np.inf);s.total=s.accepted=0;s.sum_sq=0.
        print(root.name,'old S04',singles[-1]['coverage'],flush=True)
    fresh=read(alt/'result.json')
    for p in fresh_points(alt,fresh):
        s.update(p)
    new=s.summary();new_bits=bits(s);new_ss=s.sum_sq
    first=dict(original_pass0=singles[0],original_pass1=singles[1],fresh_relocated=new,
               rays_per_head=fresh['rays'],merit_percentage_points={k:(new['coverage'][k]['hits']-
                    singles[0]['coverage'][k]['hits'])/10000 for k in new['coverage']})
    with single_path.open('x',encoding='utf8') as f:
        json.dump(first,f,indent=2)
    print('Single-header comparison',json.dumps(first),flush=True)
    s.best.fill(np.inf);s.total=s.accepted=0;s.sum_sq=0.
    adaptive=[]
    for i,root in enumerate(roots):
        for row in read(root/'result.json')['points']:
            if i==0 and row['branch']!='target':
                continue
            nav=nav_dir(row,root,roots)
            if row['id']==4:
                detail(root,row,s,nav)
            else:
                adaptive.append((root,row,nav))
    removed|=bits(s);removed_total+=s.total;removed_accepted+=s.accepted;removed_ss+=s.sum_sq
    check(not (removed&~base).any(),'Original removed hitset disagrees with audited baseline')
    rec=Recovery(s.surface,base&removed)
    # First use smaller adaptive rectangles, then remaining original native
    # spans. The unresolved masks can only shrink. Source data stays read-only.
    for root,row,nav in adaptive:
        if not rec.remaining.any():
            break
        detail(root,row,rec,nav)
    print('After other adaptive windows',rec.remaining.sum(1),flush=True)
    for root,span in sorted(spans,key=lambda item:(item[0].name,item[1]['id'])):
        if span['id']==4:
            continue
        if not rec.remaining.any():
            break
        for p in original_points(root,span):
            rec.update(p)
        print(root.name,'retained S%02d'%span['id'],rec.remaining.sum(1),flush=True)
    without=base&~rec.remaining
    check(np.array_equal(without|removed,base),'Exact original union reconstruction failed')
    points=template['points']; old_ss=points['accepted']*(points['rms_point_to_mesh_mm']/1000)**2
    n=points['total']-removed_total;a=points['accepted']-removed_accepted;ss=old_ss-removed_ss
    candidate=without|new_bits
    result=dict(original=template,without_S04=summary(template,without,n,a,ss),
                relocated_counterfactual=summary(template,candidate,n+new['points']['total'],a+new['points']['accepted'],ss+new_ss),
                removed_total=removed_total,removed_accepted=removed_accepted,
                old_unique_hit_counts=rec.remaining.sum(1).tolist(),single=first,wall_s=time.monotonic()-start,
                sample_sha256=meta['sample_sha256'],cache_sha256=cache_sha,alternative_sha256=sha(alt/'result.json'),
                limitation='Counterfactual uses unchanged other-head observations from old scene; the changed fixture may alter their occlusion. One replacement full sweep replaces both original sweeps and all S04 detail windows.')
    with output.open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2)
    print(json.dumps(result),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('fixed','alternative','cache','single','output'):
        p.add_argument(name,type=Path)
    p.add_argument('roots',type=Path,nargs='+')
    p.add_argument('--cache-sha',required=True)
    a=p.parse_args();run(a.fixed,a.alternative,a.cache,a.cache_sha,a.roots,a.single,a.output)
