"""Read-only same-exposure paired audit. No acquisition or planner import."""
import argparse
import datetime
import json
import time
from pathlib import Path
import numpy as np
if __package__:
    from . import stream_eval as se
else:
    import stream_eval as se
from stream_provenance import mobile
from stream_union import resolve_cache,load_cache,HERE


def check_variant(root,src,original):
    alt=se.read_json(root/'fusion.json')
    se.check(alt['source']==src.name and alt['source_fusion_sha256']==se.sha(src/'fusion.json')
             and alt['sha256']['scan.ply']==original['sha256']['scan.ply'],'Source mismatch')
    se.check(alt['sha256']['mobile.ply']==se.sha(root/'mobile.ply'),'Mobile hash mismatch')
    se.check(alt['trial_sha256']==se.sha(root.parent/'graph2.json'),'Changed pose record')
    fit=se.read_json(root.parent/'graph2.json')
    with np.load(src/'mobile_evidence.npz',allow_pickle=False) as a, np.load(
            root/'mobile_evidence.npz',allow_pickle=False) as b:
        for key in ('raw_pixel','raw_depth_mm'):
            np.testing.assert_array_equal(a[key],b[key])
        expected=a['reason']
        for f,g,q,ok in zip(original['frames'],alt['frames'],fit['poses'],fit['verified'],strict=True):
            for key in ('odometry','t','raw_start','raw_count','depth_file','depth_sha256','rays','stride'):
                se.check(f[key]==g[key],'Changed raw measurement metadata')
            se.check(g['estimate']==q,'Wrong pose')
            if alt['variant']=='supported' and not ok:
                block=expected[f['raw_start']:f['raw_start']+f['raw_count']]
                block[block==0]=5
        np.testing.assert_array_equal(expected,b['reason'])
    n,images=mobile(root,[dict(file='mobile.ply')],alt,depth_root=src)
    se.check(n==alt['mobile_points'] and images==original['frame_count'],'Incomplete reconstruction')
    return alt


def compare(root,source,baseline,primary,mesh):
    started=time.perf_counter()
    base,live=se.read_json(baseline),se.read_json(primary)
    src=source.resolve()
    original=se.read_json(src/'fusion.json')
    se.check(se.sha(baseline)==live['baseline_sha256'] and se.sha(mesh)==live['mesh_sha256']
             ==base['mesh_sha256'] and live['run']==src.name,'Wrong comparison')
    se.check(se.sha(src/'run.json')==base['provenance']['run_sha256'],'Changed station estimates')
    se.check(se.sha(src/'mobile_evidence.npz')==original['sha256']['mobile_evidence.npz']
             ==live['sha256']['mobile_evidence.npz'],'Wrong native data')
    meta,bits=load_cache(resolve_cache(base['cache_file']))
    se.check(meta['sources']==base['sources'] and meta['audit']==base['provenance'] and
             meta['mesh_sha256']==base['mesh_sha256'] and meta['cloud_sha256']==base['xyz_sha256'],
             'Fixed bitset provenance mismatch')
    se.check(se.sha(src/'scan.ply')==meta['sources'][0]['sha256']==live['sha256']['scan.ply']
             ==original['sha256']['scan.ply'],'Changed fixed PLY')
    se.check(se.sha(src/'mobile.ply')==live['sha256']['mobile.ply'],'Changed original mobile PLY')
    results={}
    score=se.Score(mesh,workers=1)
    for label in ('primary','continuous','supported'):
        dest=src if label=='primary' else (root/label).resolve()
        if label=='primary':
            data=original
            count,images=mobile(src,[dict(file='mobile.ply')],original)
            se.check(count==original['mobile_points'] and images==original['frame_count'],'Bad primary')
        else:
            data=check_variant(dest,src,original)
        score.total=score.accepted=0
        score.sum_sq=0.
        score.best.fill(np.inf)
        for r,row in reversed(list(zip(se.RADII,bits))):
            score.best[np.unpackbits(row).astype(bool)]=r/1000
        for block in se.blocks(dest/'mobile.ply'):
            score.update(block)
        errors=se.point_stats(score.total,score.accepted,score.sum_sq)
        score.total+=meta['total']
        score.accepted+=meta['accepted']
        score.sum_sq+=meta['sum_sq']
        summary=score.summary()
        se.check(score.total==data['merged_points'],'Merge count mismatch')
        if label=='primary':
            se.check(summary['coverage']==live['merged']['coverage'] and
                     summary['points']['accepted']==live['merged']['points']['accepted'] and
                     abs(summary['points']['rms_point_to_mesh_mm']-live['merged']['points']['rms_point_to_mesh_mm'])<1.e-10,
                     'Primary failed reproduction')
        gains={k:(v['hits']-base['fixed']['coverage'][k]['hits'])/10000
               for k,v in summary['coverage'].items()}
        results[label]=dict(merged=summary,mobile_point_errors=errors,retention=data['retention'],
            fixed_gain_pp=gains,sha256=data['sha256'],fusion_sha256=se.sha(dest/'fusion.json'),
            used_frames=sum(int(f['added']>0) for f in data['frames']),verified_native_images=data['frame_count'])
        print(label,summary['coverage'],summary['points'],errors,flush=True)
    return dict(source=src.name,protocol=live['protocol'],mesh_sha256=base['mesh_sha256'],
        baseline=baseline.name,primary=primary.name,baseline_sha256=se.sha(baseline),primary_sha256=se.sha(primary),
        fixed=base['fixed'],results=results,trial_sha256=se.sha(root/'graph2.json'),
        method='Logical ordered union of the unchanged audited fixed PLY and each separate measured mobile PLY. '
               'No new acquisitions, no variant concatenation or separate mobile coverage.',
        wall_s=round(time.perf_counter()-started,3))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for field in ('root','source','baseline','primary','mesh'):
        p.add_argument(field,type=Path)
    args=p.parse_args()
    result=compare(**vars(args))
    now=datetime.datetime.now().astimezone()
    result['time']=now.isoformat()
    file=HERE/'history'/(now.strftime('%Y%m%d-%H%M%S-%f-')+'gst-variants.json')
    with file.open('x',encoding='utf8') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    se.check(se.read_json(file)==result,'Readback failure')
    print(file,flush=True)
