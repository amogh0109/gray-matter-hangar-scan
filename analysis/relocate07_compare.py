"""Paired Release 07 vs experimental fixed-only report. Assessment only, no feedback."""
import argparse
import json
import math
from pathlib import Path

import igl
import numpy as np
import hashlib
from stream_eval import reference, sha, check
from stream_union import load_cache

HISTORY=Path(__file__).resolve().parent/'history'
CONTROL=HISTORY/'20261217-054641-647068-safety-fixed-edc4a7e5d4bd0ad6ec7603dc.json'


def verified(receipt,cache):
    r=json.loads(receipt.read_bytes())
    meta,raw=load_cache(cache/r['cache_file'])
    check(meta['role']=='fixed' and meta['sources']==r['sources'] and
          meta['mesh_sha256']==r['mesh_sha256'] and meta['audit']==r['provenance'] and
          meta['cloud_sha256']==r['xyz_sha256'],'Unmatched audit')
    bits=np.unpackbits(raw,axis=1).astype(bool)
    check(not (bits[0]&~bits[1]).any(),'Non-nested hits')
    for row,radius in zip(bits,['3mm','100mm']):
        check(row.sum()==r['fixed']['coverage'][radius]['hits'],'Changed hit count')
    check(r['fixed']['points']['total']==r['provenance']['fixed_reconstructed'] and
          r['provenance']['mobile_reconstructed']==0,'Not verified fixed measurement')
    return r,bits


def compare(root,receipt,baseline_cache,trial_cache):
    check(sha(CONTROL)=='150fcf97ab25ff619a2319a06c3478f2da07258976b7a3c774adf0166b228303',
          'Changed control receipt')
    a,x=verified(CONTROL,baseline_cache)
    b,y=verified(receipt,trial_cache)
    seal=json.loads((root/'sealed.json').read_bytes())
    check(sha(root/'fixed-stage.json')==b['provenance']['seal_sha256'] and
          b['sources'][0]['sha256']==seal['sha256']['scan.ply'],'Trial seal')
    mesh=HISTORY.parents[1]/'public/models/b787_10.stl'
    check(sha(mesh)==a['mesh_sha256']==b['mesh_sha256']==seal['source_stl_sha256'],'Object')
    for name in ['grid','installed_ids','profile','model','sequence']:
        check(a['provenance'][name]==b['provenance'][name],name)
    check(b['provenance']['layout']=='trial-p40-gst-middle24' and
          a['provenance']['layout']=='trial-p40-gst','Layout')
    check(a['fixed']['samples']==b['fixed']['samples']==1000000 and
          a['fixed']['seed']==b['fixed']['seed']==42,'Draw protocol')
    area,surface=reference(*igl.read_triangle_mesh(str(mesh)))
    digest=hashlib.sha256(surface.astype('<f8')).hexdigest()
    check(digest==a['provenance']['sample_xyz_f64le_sha256'] and
          area==a['fixed']['mesh_area_m2']==b['fixed']['mesh_area_m2'],'Draw identity')
    result=dict(control=CONTROL.name,trial=receipt.name,trial_sha256=sha(receipt),
        control_sha256=sha(CONTROL),sample_sha256=digest,seed=42,draws=len(surface),
        method='Trial minus control. Approximate paired 95% sampling intervals. One matched acquisition seed.',
        fixed_only=True,paired={})
    for before,after,key in zip(x,y,['3mm','100mm']):
        gain=int((after & ~before).sum())
        loss=int((before & ~after).sum())
        n=len(before)
        diff=(gain-loss)/n
        radius=1.96*math.sqrt(((gain+loss)/n-diff**2)/(n-1))
        result['paired'][key]=dict(control_pct=a['fixed']['coverage'][key]['percent'],
            trial_pct=b['fixed']['coverage'][key]['percent'],gain_hits=gain,loss_hits=loss,
            net_hits=gain-loss,delta_pp=round(100*diff,4),
            paired_95_pp=[100*(diff-radius),100*(diff+radius)])
    result['control_points']=a['fixed']['points']
    result['trial_points']=b['fixed']['points']
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('root','receipt','baseline_cache','trial_cache'):
        parser.add_argument(name,type=Path)
    result=compare(**vars(parser.parse_args()))
    dest=HISTORY/(Path(result['trial']).stem+'-paired.json')
    output=json.dumps(result,indent=2,allow_nan=False)
    with dest.open('x',encoding='utf8') as f:
        f.write(output)
    print(dest,output)
