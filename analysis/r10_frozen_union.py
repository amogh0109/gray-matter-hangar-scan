"""Offline union of a newer sealed fixed campaign and an earlier frozen wrist trial.

The earlier assessment surface already represents exact fixed-93 OR wrist-8
membership on the same samples. Fixed-151 includes fixed-93, so the union is
fixed-151 OR the retained earlier union. The new fixed hitset is hash-bound to
the independently evaluated campaign receipt. No acquisitions or replanning.
"""
import argparse
import hashlib
import json
from datetime import datetime
from pathlib import Path

import numpy as np
from .stream_eval import evaluate,point_stats


HERE=Path(__file__).resolve().parent
N=1_000_000
RADII=('3mm','100mm')
DTYPE=np.dtype([('xyz','<f4',3),('class','<u4')])


def digest(path):
    with path.open('rb') as file:
        return hashlib.file_digest(file,'sha256').hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def check(ok,message):
    if not ok:raise ValueError(message)


def write_json(path,value):
    with path.open('x',encoding='utf8') as file:
        json.dump(value,file,indent=2,allow_nan=False)


def hits(summary):
    return [summary['coverage'][k]['hits'] for k in RADII]


def frozen_union(manifest_path,fixed_receipt,hitset_path,old_run,old_display,old_receipt,dest):
    fixed=read(fixed_receipt)
    old=read(old_receipt)
    manifest=read(manifest_path)
    before_manifest=read(old_run/'fixed/run.json')
    replay=read(old_display/'replay-seal.json')
    check(digest(old_receipt)==replay['score_receipt_sha256'] and
          digest(old_run/'fixed/run.json')==old['fixed_manifest_sha256'], 'Old assessment provenance changed')
    check(all(digest(old_run/name)==value for name,value in replay['files'].items()),'Frozen replay files changed')
    check(all(digest(old_display/name)==value for name,value in replay['display_sha256'].items()),
          'Frozen sample classifications changed')
    check(fixed['sample_sha256']==old['sample_sha256'],'Fixed campaign sample identity differs')
    check(manifest['upload_sha256']==before_manifest['upload_sha256'] and
          manifest['layout']==before_manifest['layout'] and manifest['stages']==before_manifest['stages'] and
          manifest['spans'][:len(before_manifest['spans'])]==before_manifest['spans'] and
          manifest['details'][:len(before_manifest['details'])]==before_manifest['details'],
          'New fixed data is not an exact prefix extension')
    check(fixed['campaign_sha256']==[d['result_sha256'] for d in manifest['details']] and
          manifest['points']==fixed['combined']['points']['total'],'Campaign receipt does not match manifest')
    extension=manifest['spans'][len(before_manifest['spans']):]
    latest=extension[-fixed['windows']:]
    check(len(latest)==fixed['windows'] and all(s['kind']=='window' for s in extension) and
          sum(s['points'] for s in latest)==fixed['new_measurements']['points']['total'] and
          manifest['points']-sum(s['points'] for s in latest)==fixed['before']['points']['total'],
          'Unexpected latest extension rows')
    check(sum(s['points'] for s in before_manifest['spans'])==old['fixed']['points']['total'],
          'Frozen fixed prefix row count')
    check(len({s['raw_sha256'] for s in manifest['spans'] if s['points']})==
          sum(bool(s['points']) for s in manifest['spans']), 'Duplicate retained native payload')
    check(all(digest(Path(s['raw_path']))==s['raw_sha256'] for s in extension),'New retained native payload changed')
    check(digest(hitset_path)==fixed['hitset_sha256'],'Fixed campaign hitset file digest')
    with np.load(hitset_path,allow_pickle=False) as data:
        meta=json.loads(str(data['metadata']))
        bits=data['bits']
    check(meta['sample_sha256']==fixed['sample_sha256'] and meta['campaign_sha256']==fixed['campaign_sha256'] and
          meta['summary']==fixed['combined'] and meta['samples']==N and meta['seed']==42 and
          meta['radii_mm']==[3,100] and bits.shape==(2,N//8) and bits.dtype==np.uint8 and
          hashlib.sha256(bits).hexdigest()==meta['bits_sha256'],'Hitset metadata or bit digest mismatch')
    fixed_hits=np.unpackbits(bits,axis=1).astype(bool)
    check(fixed_hits.sum(axis=1).tolist()==hits(fixed['combined']) and
          not (fixed_hits[0]&~fixed_hits[1]).any(),'Fixed hitset accounting')
    previous=read(old_display/'surface.json')
    check(previous['sample_sha256']==old['sample_sha256'] and
          previous['fixed_manifest_sha256']==old['fixed_manifest_sha256'] and
          previous['mobile_sha256']==old['mobile_sha256'],'Earlier classification identity')
    records=np.fromfile(old_display/'surface.bin',dtype=DTYPE)
    check(len(records)==N and records['class'].max()==2,'Frozen assessment format')
    old_union=np.stack((records['class']==0,records['class']<=1))
    check(old_union.sum(axis=1).tolist()==hits(old['merged']),'Frozen union counts')
    combined=np.logical_or(fixed_hits,old_union)
    counts=combined.sum(axis=1).tolist()
    check(not (combined[0]&~combined[1]).any(),'Union thresholds not nested')
    # Derive additively from prior same-reference, same-cutoff accepted-point SSE.
    # Coverage membership itself is exact from the already independently verified bits.
    a,b,c=(old['fixed']['points'],old['merged']['points'],fixed['combined']['points'])
    n=b['total']-a['total'];accepted=b['accepted']-a['accepted']
    fusion=read(old_run/'motion/fusion.json')
    check(n==fusion['mobile_points'] and fusion['sha256']['mobile.ply']==old['mobile_sha256'] and
          n==9_917_310 and len(fusion['frames'])==8,'Frozen wrist evidence totals changed')
    check(a['cutoff_mm']==b['cutoff_mm']==c['cutoff_mm']==100.,'Point acceptance cutoff differs')
    def sse(p):return (p['rms_point_to_mesh_mm']/1000)**2*p['accepted']
    wrist_sse=sse(b)-sse(a)
    check(wrist_sse>=0,'Frozen wrist squared residual is negative')
    merged=dict(fixed['combined'],coverage={k:dict(hits=h,percent=h*100/N,
        wilson_95_percent=evaluate.wilson_percent(h,N)) for k,h in zip(RADII,counts)},
        points=point_stats(c['total']+n,c['accepted']+accepted,sse(c)+wrist_sse))
    window_count=sum(d['windows'] for d in manifest['details'])
    result=dict(scope=f'Frozen-old-rover diagnostic; {window_count}-window same-layout staged fixed data plus eight old wrist frames; no replanning or new capture.',
        run=str(dest),fixed=fixed['combined'],merged=merged,previous_93_window_union=old['merged'],
        fixed_manifest_sha256=digest(manifest_path),fixed_receipt_sha256=digest(fixed_receipt),
        fixed_hitset_sha256=digest(hitset_path),old_replay_seal_sha256=digest(old_display/'replay-seal.json'),
        old_receipt_sha256=digest(old_receipt),old_fixed_manifest_sha256=old['fixed_manifest_sha256'],
        mobile_sha256=old['mobile_sha256'],sample_sha256=old['sample_sha256'],
        campaign_sha256=fixed['campaign_sha256'],adaptive_windows=window_count,
        frozen_wrist_frames=8,frozen_wrist_rows=n,
        marginal_percentage_points={k:(h-f)/10000 for k,h,f in zip(RADII,counts,hits(fixed['combined']))},
        metric='Exact OR of independently verified matching area draws. RMS derived from additive saved squared residuals; no new point-to-mesh evaluation.',
        time=datetime.now().astimezone().isoformat())
    records['class']=np.where(combined[0],0,np.where(combined[1],1,2))
    surface=records.tobytes()
    lighting=(old_display/'lighting.bin').read_bytes()
    display_meta=dict(previous,run_id=dest.name,counts=[counts[0],counts[1]-counts[0],N-counts[1]],
        cumulative_hits=counts,fixed_manifest_sha256=result['fixed_manifest_sha256'],
        sha256=hashlib.sha256(surface).hexdigest(),scope=result['scope'],
        fixed_adaptive_windows=result['adaptive_windows'],frozen_wrist_frames=8)
    dest.mkdir()
    for name,body in (('surface.bin',surface),('lighting.bin',lighting)):
        with (dest/name).open('xb') as file:file.write(body)
    write_json(dest/'surface.json',display_meta)
    receipt=HERE/'history'/(datetime.now().strftime('%Y%m%d-%H%M%S-%f')+f'-r10-{window_count}-frozen-wrist.json')
    result['display_sha256']={name:digest(dest/name) for name in ('surface.bin','lighting.bin','surface.json')}
    write_json(receipt,result)
    print(receipt,json.dumps(result,indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('manifest','fixed_receipt','hitset','old_run','old_display','old_receipt','dest'):
        parser.add_argument(name,type=Path)
    args=parser.parse_args()
    frozen_union(args.manifest,args.fixed_receipt,args.hitset,args.old_run,args.old_display,args.old_receipt,args.dest)
