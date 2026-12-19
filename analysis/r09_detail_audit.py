"""Isolated paired whole-object assessment of sealed R09 detail windows."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from .r08_audit import score_instance,corrected,se,check,REF,angles,project,WIRE,sha,read
from rebuild.r08_calibration import calibrate


def initial(cache,fixed,old):
    s=score_instance()
    for seq,receipt in enumerate(old['verified']):
        root=fixed.parent/f'pass{seq}'
        file=cache/f'pass{seq}.npz'
        check(sha(root/'fixed-stage.json')==receipt['sha'] and sha(file)==receipt['cache_sha256'],
              'Changed baseline receipt')
        with np.load(file,allow_pickle=False) as z:
            meta=json.loads(str(z['metadata']))
            bits=z['bits']
        check(meta['bits_sha256']==hashlib.sha256(bits).hexdigest()==receipt['bits_sha256'],
              'Changed hitset')
        for r,b in zip(se.RADII,bits):
            hit=np.unpackbits(b).astype(bool)
            s.best[hit]=np.minimum(s.best[hit],r/1000)
        s.total+=meta['total']
        s.accepted+=meta['accepted']
        s.sum_sq+=meta['ss']
    check(s.summary()==old['fixed'],'Baseline score mismatch')
    return s


def detail(out,row,s,nav_root=None):
    nav=(out if nav_root is None else nav_root)/row['evidence']
    check(sha(nav)==row['fit']['measurement_sha256'],'Navigation evidence changed')
    with np.load(nav,allow_pickle=False) as z:
        fit=calibrate(z,row)
        a,e=z['full_azimuth'],z['full_elevation']
        check((len(a),len(e))==(80555,32446) and z['ranges'].shape==(5028,2025),'Detail/coarse grid')
        pitch=2*np.pi/len(a)
        np.testing.assert_allclose(a,np.arange(len(a))*pitch,atol=1e-10,rtol=0)
        np.testing.assert_allclose(e,np.deg2rad(-55)+(np.arange(len(e))+.5)*pitch,atol=1e-10,rtol=0)
        cp=2*np.pi/5028
        np.testing.assert_allclose(z['azimuth'],np.arange(5028)*cp,atol=1e-10,rtol=0)
        np.testing.assert_allclose(z['elevation'],np.deg2rad(-55)+(np.arange(2025)+.5)*cp,atol=1e-10,rtol=0)
        pose=(z['origin'],z['rotation'],(np.cos(a),np.sin(a),np.cos(e),np.sin(e)))
    for k,v in fit.items():
        np.testing.assert_allclose(v,row['fit'][k],rtol=1e-8,atol=1e-10,err_msg=k)
    wire=hashlib.sha256()
    cloud=hashlib.sha256()
    c0,c1,r0,r1=row['window']
    previous=-1
    with (out/row['raw']).open('rb') as f:
        for start in range(0,row['points'],se.BLOCK):
            n=min(se.BLOCK,row['points']-start)
            a=np.fromfile(f,WIRE,count=n)
            index=a['index']
            col,rr=np.divmod(index,32446)
            check(len(a)==n and int(index[0])>previous and (index[1:]>index[:-1]).all()
                and ((col>=c0)&(col<c1)&(rr>=r0)&(rr<r1)).all()
                and ((a['range']>=.4)&(a['range']<=120.)).all(),'Invalid retained native detail row')
            previous=int(index[-1])
            wire.update(a)
            points=corrected(project(a,pose),row['fit'])
            cloud.update(points)
            s.update(points)
        check(not f.read(1),'Extra detail data')
    check(wire.hexdigest()==row['raw_sha256'] and cloud.hexdigest()==row['xyz_sha256'],'Detail projection mismatch')


def run(out,cache,fixed,old):
    begin=time.monotonic()
    result=read(out/'result.json')
    plan=read(out/'plan.json')
    check(result['engine']=='mujoco_warp.rays' and result['source_sha256']==sha(REF)
          and result['baseline_sha256']==old['run_sha256']==sha(fixed/'run.json')
          and result['plan_sha256']==sha(out/'plan.json'),'Detail source or plan changed')
    for path,h in result['sha256'].items():
        check(sha(out/path)==h,'Changed detailed evidence')
    check(sha(out/'physics-seating.json')==result['sha256']['physics-seating.json'],'Seat digest')
    seats=read(out/'physics-seating.json')
    check(seats['verified'] and not seats['collisions'],'Changed fixture support')
    baseline=old['fixed']
    scores={}
    for branch in ('control','target'):
        s=initial(cache,fixed,old)
        rows=[r for r in result['points'] if r['branch']==branch]
        check(len(rows)==len(plan['pairs']),'Detail branch count')
        for row,pair in zip(rows,plan['pairs'],strict=True):
            check(row['id']==pair[branch]['sid'] and row['window']==pair[branch]['window']
                  and row['rays']==plan['window_cells'] and read(out/f"{branch}-S{row['id']:02}.json")==row,
                  'Wrong window or branch')
            detail(out,row,s)
        stats=s.summary()
        points=stats['points']
        base=baseline['points']
        extra=points['accepted']-base['accepted']
        extra_rms=np.sqrt(max(0,(s.sum_sq-sum(x['ss'] for x in old['verified']))/extra))*1000 if extra else None
        scores[branch]=dict(combined=stats,rays=sum(r['rays'] for r in rows),
            extra_total=points['total']-base['total'],extra_accepted=extra,
            extra_dropped=points['dropped']-base['dropped'],extra_rms_mm=extra_rms,
            delta_percentage_points={k:(v['hits']-baseline['coverage'][k]['hits'])/10000
                                     for k,v in stats['coverage'].items()})
        print(branch,scores[branch],flush=True)
    check(scores['control']['rays']==scores['target']['rays'],'Unmatched native ray budget')
    return dict(baseline=baseline,branches=scores,fixed_sha256=old['run_sha256'],
                detail_sha256=sha(out/'result.json'),sample_sha256=old['sample_sha256'],
                wall_s=time.monotonic()-begin,metric='Whole object, seed 42, 1M same area samples, >100mm discarded.')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('detail',type=Path)
    p.add_argument('cache',type=Path)
    p.add_argument('fixed',type=Path)
    p.add_argument('old',type=Path)
    p.add_argument('output',type=Path)
    a=p.parse_args()
    value=run(a.detail,a.cache,a.fixed,read(a.old))
    with a.output.open('x',encoding='utf8') as f:
        json.dump(value,f,indent=2,allow_nan=False)
