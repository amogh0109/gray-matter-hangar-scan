"""Measured-only range, repeated ray and lossless compact storage study."""
import argparse
import json
from pathlib import Path
import time
import zlib
import numpy as np
from rebuild.r08_compact import retained_path
from rebuild.native import EVIDENCE


def bound(data,value):
    lo,hi=0,len(data)
    while lo<hi:
        mid=(lo+hi)//2
        if int(data[mid]['ray_index'])<value:
            lo=mid+1
        else:
            hi=mid
    return lo


def quantiles(values):
    return np.quantile(values,[.05,.25,.50,.75,.90,.95,.99]).tolist()


def compression(records):
    raw=records.tobytes()
    direct=zlib.compress(raw,1)
    ids=records['ray_index']
    ranges=records['range_m'].view('<u4')
    d1=np.diff(ids,prepend=np.uint32(0))
    d2=np.diff(ranges,prepend=np.uint32(0))
    # Preserve uint32 bit patterns and exact native float32 range.
    blocks=[]
    for delta in (d1,d2):
        packed=np.ascontiguousarray(delta.view('u1').reshape(-1,4).T)
        blob=zlib.compress(packed,1)
        unpacked=np.frombuffer(zlib.decompress(blob),'u1').reshape(4,-1).T.copy().view('<u4').ravel()
        restored=np.cumsum(unpacked,dtype='<u4')
        np.testing.assert_array_equal(restored,ids if len(blocks)==0 else ranges)
        blocks.append(blob)
    return len(raw),len(direct),sum(map(len,blocks))+16


def main(job):
    reports=[json.loads((job/f'pass{i}'/'run.json').read_bytes()) for i in (0,1)]
    if any(r['engine']!='mujoco_warp.rays' or not r['compact'] for r in reports):
        raise ValueError('Expected sealed R08 official measurements')
    ranges=[]
    differences=[]
    matched=total=0
    compressed=np.zeros(3,dtype=np.int64)
    pitch=2*np.pi/80555
    calibration=[]
    incidence=[]
    incidence_count=0
    rows=32446
    kstep=8
    for s0,s1 in zip(*[r['stations'] for r in reports],strict=True):
        if s0['id']!=s1['id']:
            raise ValueError('Station mismatch')
        maps=[np.memmap(retained_path(job/f'pass{seq}',s),mode='r',dtype=EVIDENCE)
              for seq,s in enumerate((s0,s1))]
        a,b=maps
        for k in np.linspace(0,len(a)-65536,8,dtype=int):
            tile=a[k:k+65536].copy()
            compressed+=compression(tile)
            ranges.append(tile['range_m'][::16].copy())
            lo=bound(b,int(tile['ray_index'][0]))
            hi=bound(b,int(tile['ray_index'][-1])+1)
            other=b[lo:hi].copy()
            if len(other):
                compressed+=compression(other)
                ranges.append(other['range_m'][::16].copy())
                _,i,j=np.intersect1d(tile['ray_index'],other['ray_index'],assume_unique=True,return_indices=True)
                matched+=len(i)
                if len(i):
                    differences.append(np.abs(tile['range_m'][i].astype(float)-other['range_m'][j])*1000)
            total+=len(tile)
            # Spatial finite differences from original measured rays only.
            # Tile centers are chosen independently of geometry and scores.
            sample=tile[::16]
            ids=sample['ray_index'].astype(np.int64)
            range_center=sample['range_m'].astype(float)
            neighbors=np.column_stack((ids-kstep*rows,ids+kstep*rows,ids-kstep,ids+kstep))
            col,row=np.divmod(ids,rows)
            valid=(col>=kstep)&(col<80555-kstep)&(row>=kstep)&(row<rows-kstep)
            incidence_count+=len(ids)
            lo=bound(a,max(0,int(neighbors.min())))
            hi=bound(a,min(80555*rows,int(neighbors.max())+1))
            nearby=a[lo:hi].copy()
            if len(nearby):
                ix=np.searchsorted(nearby['ray_index'],neighbors).clip(0,len(nearby)-1)
                matched_neighbors=nearby['ray_index'][ix]==neighbors
                rad=nearby['range_m'][ix].astype(float)
                el=np.deg2rad(-55)+(row+.5)*pitch
                valid&=matched_neighbors.all(1)&(np.max(abs(rad-range_center[:,None]),axis=1)<.25)&(np.cos(el)>.1)
                gx=(rad[:,1]-rad[:,0])/(2*kstep*pitch*range_center*np.maximum(.1,np.cos(el)))
                gy=(rad[:,3]-rad[:,2])/(2*kstep*pitch*range_center)
                c=1/np.sqrt(1+gx*gx+gy*gy)
                incidence.append(np.column_stack((range_center[valid],c[valid])))
        calibration.append([s['fit'] for s in (s0,s1)])
        del a,b,maps
    r=np.concatenate(ranges)
    d=np.concatenate(differences)
    angles=np.concatenate(incidence)
    normal_pitch=angles[:,0]*pitch*1000
    expanded=normal_pitch/angles[:,1]
    fit0,fit1=zip(*calibration)
    fits=[*fit0,*fit1]
    return dict(sample_range_count=len(r),quantiles=[5,25,50,75,90,95,99],
                range_m=quantiles(r),normal_pitch_mm=quantiles(r*pitch*1000),
                angle_one_axis_mm=quantiles(r*np.deg2rad(8/3600)*1000),
                beam_fwhm_upper_mm=quantiles((.0035+.00023*r)*1000),
                matched=matched,initial_ray_count=total,matched_fraction=matched/total,
                raw_repeat_abs_mm=quantiles(d),range_difference_over_3mm=int(np.sum(d>3)),
                measured_normal_support=len(angles),measured_normal_candidates=incidence_count,
                incidence_cosine=quantiles(angles[:,1]),
                incidence_expanded_pitch_mm=quantiles(expanded),
                local_lattice_max_nearest_mm=quantiles(np.hypot(normal_pitch,expanded)/2),
                compression_sample_bytes=compressed.tolist(),
                fit_holdout_before_p50_mm=quantiles([f['holdout_abs_mm_before'][0] for f in fits]),
                fit_holdout_after_p50_mm=quantiles([f['holdout_abs_mm_after'][0] for f in fits]),
                fit_holdout_after_p90_mm=quantiles([f['holdout_abs_mm_after'][1] for f in fits]),
                repeat_fit_translation_difference_mm=quantiles([np.linalg.norm(np.array(a['translation_m'])-b['translation_m'])*1000
                                                                for a,b in calibration]),
                repeat_fit_rotation_difference_mrad=quantiles([np.linalg.norm(np.array(a['rotation_delta'])-b['rotation_delta'])*1000/np.sqrt(2)
                                                               for a,b in calibration]))


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('job',type=Path)
    p.add_argument('out',type=Path)
    args=p.parse_args()
    start=time.monotonic()
    report=main(args.job)
    report['elapsed_s']=time.monotonic()-start
    with args.out.open('x',encoding='utf8') as stream:
        json.dump(report,stream,indent=2,allow_nan=False)
    print(json.dumps(report,indent=2))
