"""Offline measured-only replay of R11 rejected wrist exposures."""
import argparse
import json
import hashlib
from pathlib import Path
import time
import numpy as np

from rebuild.r08_registration import Reference,stable_pixels
from rebuild.r08_optical import local
from rebuild.r09_store import measured
from rebuild.r12_registration import relocalize
from rebuild.r09_registration import measured_patch
from rebuild.r12_sensor import register_depth


def reference(job,index=None):
    req=json.loads((job/'motion/request.json').read_bytes())
    fixed=job/'fixed';path=fixed/'run.json'
    if hashlib.sha256(path.read_bytes()).hexdigest()!=req['fixed_sha256']:
        raise ValueError('Changed fixed measurement manifest')
    ref=Reference.__new__(Reference)
    if index is None:
        path=fixed/'mission.npz'
        if hashlib.sha256(path.read_bytes()).hexdigest()!=req['index_sha256']:
            raise ValueError('Changed measured planning index')
        with np.load(path,allow_pickle=False) as z:
            p=np.concatenate((z['landmarks'],z['display']))
        ref.index=p[np.argsort(p[:,0])]
        mode='measured planning index, preliminary'
    else:
        meta=json.loads((index.parent/'index.json').read_bytes())
        p=np.load(index,allow_pickle=False,mmap_mode='r')
        if hashlib.sha256(p).hexdigest()!=meta['index_sha'] or meta['fixed_sha']!=json.loads((fixed/'fixed-index.json').read_bytes())['sha256']:
            raise ValueError('Changed exact registration index')
        ref.index=p;mode='exact original deterministic measured registration index'
    return ref,mode,json.loads((fixed/'run.json').read_bytes())


def run(job,index,frames,out,keyframes=False,base_estimates=None,mode='relocalize',sequential=False):
    ref,reference_mode,report=reference(job,index)
    eyes=np.asarray([r['xyz'] for r in report['stations']]);margin=report['acquisition']['fixture_margin_m']
    rows=[];known={};keycache={};previous=None
    base_data=json.loads(base_estimates.read_bytes())['estimates'] if base_estimates else None
    base_time=np.array([r['t'] for r in base_data]) if base_data else None
    if keyframes:
        for f in sorted((job/'motion/mr130').glob('*.json')):
            r=json.loads(f.read_bytes())
            if r['accepted']:
                known[int(f.stem)]=r
    for i in frames:
        start=time.monotonic();entry=json.loads((job/'motion/mr130'/f'{i:05d}.json').read_bytes())
        depth,_=measured(job/'motion',i,entry)
        pixels=stable_pixels(depth)
        if len(pixels)!=entry['stable_pixels']:
            raise ValueError('Changed native stable pixel selection')
        px=pixels[::max(1,len(pixels)//45000)]
        source=local(px,depth.ravel()[px]);C=np.asarray(entry['prior_covariance'],float)
        # Archived receipt lacks the raw full covariance matrix. Use the logged
        # maximum raw position and angular sigmas on planar axes; retain the
        # measured chain's nonplanar marginal variances. This preliminary
        # conservative independent envelope is distinct from live full C.
        variance=np.diag(C).copy();variance[:2]=np.maximum(variance[:2],entry['uncertainty_m']**2)
        variance[5]=max(variance[5],entry['uncertainty_rad']**2)
        raw_cov=np.diag(variance)
        independent=[];witness_ids=[]
        if keyframes:
            center=np.array(entry['prediction'])[:3,3]
            choices=sorted((float(np.linalg.norm(np.array(r['estimated_world_T_camera'])[:3,3]-center)),k)
                           for k,r in known.items() if k<i)
            for distance,k in choices[:7]:
                if distance>5.:
                    continue
                if k not in keycache:
                    z,ids=measured(job/'motion',k,known[k]);ids=ids[::max(1,len(ids)//5000)]
                    keycache[k]=measured_patch(local(ids,z.ravel()[ids]),np.array(known[k]['estimated_world_T_camera']))
                if keycache[k] is not None:
                    independent.append(keycache[k]);witness_ids.append(k)
        point_info={}
        if base_data:
            j=int(np.argmin(abs(base_time-entry['t'])))
            if abs(base_time[j]-entry['t'])>1e-4:
                raise ValueError('No matching measured base pose for exposure')
            T,gate,ids,xyz,count=register_depth(depth,ref,eyes,margin,np.array(entry['prior']),
                              np.array(base_data[j]['pose']),raw_cov,mode=mode,
                              prediction=np.array(entry['prediction']),tracking_covariance=C,
                              previous=previous,keyframes=independent)
            point_info=dict(native_points=len(ids),native_ids_sha256=hashlib.sha256(ids).hexdigest(),
                            xyz_sha256=hashlib.sha256(xyz).hexdigest())
            if sequential and gate['accepted']:
                chosen_ids=ids[::max(1,len(ids)//5000)]
                previous=measured_patch(local(chosen_ids,depth.ravel()[chosen_ids]),T)
        else:
            T,gate=relocalize(source,ref,np.array(entry['prediction']),np.array(entry['prior']),raw_cov,eyes,margin,independent)
        rows.append(dict(frame=i,old_accepted=entry['accepted'],old_reason=entry['reason'],new=gate,
                         stable_pixels=len(pixels),estimated_camera=T.tolist(),wall_s=time.monotonic()-start,
                         eligible_prior_keyframes=witness_ids,**point_info))
        print(i,entry['reason'],gate['accepted'],gate['reason'],gate.get('held_p90_mm'),gate.get('raw_map_translation_m'),flush=True)
    with out.open('x',encoding='utf8') as f:
        json.dump(dict(reference=reference_mode,mode=mode,sequential=sequential,frames=rows,
                       qualification='Measured-only replay, no reference mesh or truth poses; raw covariance envelope from logged marginal uncertainty.'),f,indent=2)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('job',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--index',type=Path);p.add_argument('--frames',type=int,nargs='+',required=True)
    p.add_argument('--keyframes',action='store_true')
    p.add_argument('--base-estimates',type=Path);p.add_argument('--mode',choices=('track','relocalize'),default='relocalize')
    p.add_argument('--sequential',action='store_true')
    a=p.parse_args();run(a.job,a.index,a.frames,a.output,a.keyframes,a.base_estimates,a.mode,a.sequential)
