"""Opt-in external D435f calibration diagnostic. Never imported by acquisition.

Pair two independent physical sessions for one frontal white-target condition.
The report is an empirical summary, never a replacement for a measurement.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import numpy as np

SDK='50d06ec64d2c9b3d857ba0a1cb9cd04a38ef2160'
EXPECTED={'camera':'D435f','format':'Z16','usb':'3.1 Gen 1','target':'white_flat_frontal',
          'post_processing':False,'auto_exposure':True,'emitter_mw':150,
          'provenance':'physical','depth_unit_m':.001}
MATCH=('unit_id','firmware','preset','fps','z_m','fx','fy','cx','cy','lighting_id')


def check(ok,text):
    if not ok:
        raise ValueError(text)


def metadata(d):
    check(all(d.get(k)==v for k,v in EXPECTED.items()),'Unexpected camera or test condition')
    check(all(isinstance(d.get(k),str) and d[k].strip() for k in
              ('session_id','unit_id','firmware','preset','lighting_id')),'Missing session label')
    check(d['fps'] in (6,15,30) and .28<=d['z_m']<=2.,'Unsupported HD test mode')
    check(0<=d['ambient_c']<=35 and 0<=d['case_c']<=50 and 0<=d['projector_c']<60,
          'Outside declared thermal envelope')
    check(0<d['cx']<1280 and 0<d['cy']<720 and
          all(math.isfinite(d[k]) and d[k]>0 for k in ('fx','fy','distance_uncertainty_m')),
          'Bad optical calibration')
    return d


def match(a,b):
    metadata(a)
    metadata(b)
    check(a['session_id']!=b['session_id'] and a['sha256']!=b['sha256'],
          'Validation requires a separate measured session')
    check(all(a[k]==b[k] for k in MATCH),'Unmatched acquisition conditions')


def bounds(n):
    # Match the chosen SDK revision's float32 truncation.
    return [int(np.float32(n)*(np.float32(.5)+np.float32(k)*np.float32(.8))) for k in (-.5,.5)]


def raw_stats(raw):
    """Evaluate raw fill before any downstream outlier rejection."""
    check(raw.ndim==3 and raw.shape[0]==40 and raw.dtype==np.dtype('<u2'),'Expected 40 Z16 frames')
    n=raw.shape[1]*raw.shape[2]
    valid=np.count_nonzero(raw,axis=(1,2))
    pixel_count=(raw!=0).sum(axis=0)
    ratios=[]
    for start in range(0,raw.shape[1],16):
        z=raw[:,start:start+16].astype(float)
        empty=(z==0).all(axis=0)
        z[z==0]=np.nan
        # Define ratio zero for empty records per SDK, never count these as observations.
        ratio=np.zeros(empty.shape)
        if (~empty).any():
            v=z[:,~empty]
            ratio[~empty]=np.nanstd(v,axis=0)/np.nanmedian(v,axis=0)
        ratios.append(ratio)
    check(np.all(valid>0),'Missing entire frame')
    return dict(fill_pct=float(valid.mean()*100/n),below_99=int((valid*100<99*n).sum()),
                min_fill_pct=float(valid.min()*100/n),never_observed=int((pixel_count==0).sum()),
                temporal_readme_pct=100*float(np.median(np.vstack(ratios))),
                observations=int(valid.sum()),opportunities=n*40)


def session(path,meta):
    with path.open('rb') as f:
        check(hashlib.file_digest(f,'sha256').hexdigest()==meta['sha256'],'Capture digest mismatch')
    data=np.load(path,mmap_mode='r',allow_pickle=False)
    check(data.shape==(40,720,1280) and data.dtype==np.dtype('<u2'),'Expected native Z16')
    y0,y1=bounds(720)
    x0,x1=bounds(1280)
    roi=data[:,y0:y1,x0:x1]
    result=raw_stats(roi)
    y,x=np.indices(roi.shape[1:])
    design=np.stack([np.ones_like(x),(x+x0-meta['cx'])/meta['fx'],(y+y0-meta['cy'])/meta['fy']],axis=2)
    spatial=[]
    bias=[]
    for frame in roi:
        valid=frame!=0
        z=frame[valid]*meta['depth_unit_m']
        p=design[valid]
        fit=np.linalg.solve(p.T@p,p.T@(1/z))
        spatial.append(float(np.std(z*(p@fit)-1)*100))
        bias.append(float(100*(np.median(z)/meta['z_m']-1)))
    return dict(result,metadata=meta,mean_spatial_proxy_pct=float(np.mean(spatial)),
                median_bias_pct=float(np.median(bias)),sdk_roi_xyxy=[x0,y0,x1,y1])


def report(training,holdout):
    a,b=[json.loads(p.with_suffix('.json').read_bytes()) for p in (training,holdout)]
    match(a,b)
    first,second=session(training,a),session(holdout,b)
    keys=['fill_pct','temporal_readme_pct','mean_spatial_proxy_pct','median_bias_pct']
    return dict(schema='d435f-white-observation-v1',sdk=SDK,training=first,holdout=second,
                physical_invalid_fraction=1-first['observations']/first['opportunities'],
                held_out_minus_training_pp={k:second[k]-first[k] for k in keys},
                limitation='Conditional raw invalidity includes all failure mechanisms. '
                           'Do not add to geometric rejection, extrapolate to objects or deploy automatically.')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('training','holdout','output'):
        p.add_argument(k,type=Path)
    args=p.parse_args()
    result=report(args.training,args.holdout)
    with args.output.open('x') as f:
        json.dump(result,f,allow_nan=False,indent=2)
