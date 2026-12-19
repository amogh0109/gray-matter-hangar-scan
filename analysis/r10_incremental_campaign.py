"""Extend verified offline sample hitsets with exactly audited new rectangles."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from .r08_audit import check,read,sha,score_instance,se,REF,project,corrected,WIRE
from .r09_detail_audit import detail
from .r09_detail_stage_audit import disjoint
from rebuild.r08_calibration import calibrate


class MeasuredCalibrationCache:
    """Re-estimate a sealed navigation exposure once, verify every raw rectangle."""
    def __init__(self):
        self.models={}

    def check_detail(self,root,row,score,nav_root):
        nav=(nav_root/row['evidence']).resolve()
        key=(nav,row['fit']['measurement_sha256'])
        if key not in self.models:
            check(sha(nav)==key[1],'Changed navigation evidence')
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
            self.models[key]=(fit,pose)
        fit,pose=self.models[key]
        np.testing.assert_array_equal(row['xyz'],pose[0])
        np.testing.assert_array_equal(row['rotation'],pose[1])
        for k,v in fit.items():
            np.testing.assert_allclose(v,row['fit'][k],rtol=1e-8,atol=1e-10,err_msg=k)
        c0,c1,r0,r1=row['window'];last=-1
        wire=hashlib.sha256();cloud=hashlib.sha256()
        with (root/row['raw']).open('rb') as f:
            for start in range(0,row['points'],se.BLOCK):
                n=min(se.BLOCK,row['points']-start)
                r=np.fromfile(f,WIRE,count=n);idx=r['index'];col,rr=np.divmod(idx,32446)
                check(len(r)==n and int(idx[0])>last and (idx[1:]>idx[:-1]).all() and
                      ((col>=c0)&(col<c1)&(rr>=r0)&(rr<r1)).all() and
                      ((r['range']>=.4)&(r['range']<=120.)).all(),'Invalid retained native detail row')
                last=int(idx[-1]);wire.update(r)
                p=corrected(project(r,pose),row['fit']);cloud.update(p);score.update(p)
            check(not f.read(1),'Extra detail data')
        check(wire.hexdigest()==row['raw_sha256'] and cloud.hexdigest()==row['xyz_sha256'],'Detail projection mismatch')


def audit(out,roots,prior,output,hitset,prior_sha,cache_calibration=False):
    start=time.monotonic()
    record=read(out/'result.json'); plan=read(out/'plan.json')
    check(sha(prior)==prior_sha,'Changed cache file')
    with np.load(prior,allow_pickle=False) as z:
        meta=json.loads(str(z['metadata'])); bits=z['bits']
    hashes=[sha(r/'result.json') for r in roots]
    check(meta['campaign_sha256']==hashes==record['campaign_sha256'] and
          hashlib.sha256(bits).hexdigest()==meta['bits_sha256'],'Changed prior verified hitset')
    check(meta['samples']==1_000_000 and meta['seed']==42 and
          meta['radii_mm']==list(se.RADII) and meta['hits']==[int(np.unpackbits(b).sum()) for b in bits],
          'Invalid prior sample cache')
    check(record['source_sha256']==sha(REF) and record['plan_sha256']==sha(out/'plan.json') and
          record['engine']=='mujoco_warp.rays','Changed new source or engine')
    for name,h in record['sha256'].items():
        check(sha(out/name)==h,'New campaign artifact mismatch')
    seats=read(out/'physics-seating.json')
    check(seats['verified'] and not seats['collisions'],'Fixture contact')
    old=[]
    for i,r in enumerate(roots):
        old.extend(p for p in read(r/'result.json')['points'] if i>0 or p['branch']=='target')
    check(len(record['points'])<=len(plan['windows']) and
          (record['status']=='bounded lease stop' or len(record['points'])==len(plan['windows'])),
          'Incomplete campaign')
    s=score_instance();calibration=MeasuredCalibrationCache()
    for i,row in enumerate(record['points']):
        choice=plan['windows'][i]
        check(row['window_id']==i and row['id']==choice['sid'] and row['window']==choice['window'] and
              row['rays']==choice.get('window_cells',plan['window_cells']) and row['reobserve']==choice['reobserve'],
              'Changed native selection')
        overlap=[p for p in old if p['id']==row['id'] and not disjoint(p['window'],row['window'])]
        check(len(overlap)==choice['previous_overlap_count'] and
              all(p['noise_sequence']!=row['noise_sequence'] for p in overlap),'Repeated measurement RNG')
        nav=Path(row['calibration_root']).resolve() if row.get('calibration_source')=='campaign' else out
        check(nav.resolve() in [p.resolve() for p in [*roots,out]],'Calibration evidence location')
        if cache_calibration:
            calibration.check_detail(out,row,s,nav)
        else:
            detail(out,row,s,nav)
        print(i,row['id'],row['points'],flush=True)
    for nav,h in calibration.models:
        check(sha(nav)==h,'Navigation file changed during incremental scoring')
    after_new=s.summary()
    old_summary=meta['summary']; p=old_summary['points']
    for radius,b in zip(se.RADII,bits):
        mask=np.unpackbits(b).astype(bool)
        s.best[mask]=np.minimum(s.best[mask],radius/1000)
    s.total+=p['total'];s.accepted+=p['accepted'];s.sum_sq+=p['accepted']*(p['rms_point_to_mesh_mm']/1000)**2
    combined=s.summary()
    merged=np.stack([np.packbits(s.best<=r/1000) for r in se.RADII])
    meta=dict(radii_mm=list(se.RADII),hits=[int(np.unpackbits(b).sum()) for b in merged],samples=1_000_000,
              seed=42,sample_sha256=meta['sample_sha256'],campaign_sha256=[*hashes,sha(out/'result.json')],
              bits_sha256=hashlib.sha256(merged).hexdigest(),summary=combined)
    with hitset.open('xb') as f:
        np.savez_compressed(f,bits=merged,metadata=json.dumps(meta))
    result=dict(before=old_summary,combined=combined,new_measurements=after_new,windows=len(record['points']),
                incremental_rays=sum(r['rays'] for r in record['points']),wall_s=time.monotonic()-start,
                campaign_sha256=meta['campaign_sha256'],hitset_sha256=sha(hitset),sample_sha256=meta['sample_sha256'],
                unique_reestimated_calibrations=len(calibration.models) if cache_calibration else len(record['points']),
                marginal_percentage_points={k:(combined['coverage'][k]['hits']-old_summary['coverage'][k]['hits'])/10000
                                            for k in combined['coverage']})
    with output.open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('out','prior','output','hitset'):
        p.add_argument(name,type=Path)
    p.add_argument('roots',type=Path,nargs='+')
    p.add_argument('--prior-sha',required=True)
    p.add_argument('--cache-calibration',action='store_true')
    a=p.parse_args(); audit(a.out,a.roots,a.prior,a.output,a.hitset,a.prior_sha,a.cache_calibration)
