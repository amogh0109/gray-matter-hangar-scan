"""Offline-independent calibration and bounded assembly of two sealed R08 measurement passes."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import time
import numpy as np
from .r08_calibration import calibrate,transform
from .p40_trial import R08_IDS as IDS, R08_LAYOUT as LAYOUT
from .r08_capture import digest,require,save

def fit_station(nav_path):
    with np.load(nav_path,allow_pickle=False) as z:
        model=calibrate(z,dict(xyz=z['origin'],rotation=z['rotation']))
    with Path(nav_path).open('rb') as f:
        model['measurement_sha256']=hashlib.file_digest(f,'sha256').hexdigest()
    return model


def correct_pose(origin,rotation,fit):
    if not fit['accepted']:
        return origin,rotation
    return np.asarray(origin)+fit['translation_m'], np.array(fit['rotation_delta'])@rotation


def correct_ranges(ranges,fit):
    if not fit['accepted']:
        return ranges
    return (ranges+fit['offset_m'])/(1.+fit['scale_ppm']*1e-6)


def header(npoints):
    return (f'ply\nformat binary_little_endian 1.0\ncomment metres Z up{" "*(12-len(str(npoints)))}\n'
            f'element vertex {npoints}\nproperty float x\nproperty float y\nproperty float z\nend_header\n').encode()



def read(path):
    return json.loads(path.read_text(encoding='utf8'))


def inspect(root,seq):
    seal=read(root/'fixed-stage.json')
    require(digest(root/'request.json')==seal['request_sha256'],'Changed capture request')
    hashes=seal['sha256']
    for name in ('run.json','physics-seating.json'):
        require(digest(root/name)==hashes[name],'Broken seal: '+name)
    req=read(root/'request.json')
    run=read(root/'run.json')
    seats=read(root/'physics-seating.json')
    require(not req['check_only'] and req['sequence']==run['sequence']==seq and
            req['layout']==run['layout']==LAYOUT and req['profile']==run['profile']=='1/1' and
            req['grid']==[80555,32446] and req['seed']==run['native_seed'] and
            req['ids']==run['installed_ids']==list(IDS) and
            [s['id'] for s in run['stations']]==list(IDS),'Unexpected acquisition')
    require(seats['verified'] and len(seats['planned_seating'])==45 and
            not seats['collisions'] and not run['collisions'],'Unverified seats or contact')
    require(run['points']==sum(s['points'] for s in run['stations']),'Station totals disagree')
    return req,run,hashes


def stream_pass(root,seq,meta,hashes,cloud,base,progress):
    source=hashlib.sha256()
    reports=[]
    offset=0
    with (root/'scan.ply').open('rb') as f:
        length=(root/'scan.ply').stat().st_size-12*meta['points']
        require(0<length<4096,'Unexpected header size')
        text=f.read(length)
        require(text==header(meta['points']),'Expected native XYZ header')
        source.update(text)
        for station in meta['stations']:
            sid=station['id']
            path=f'evidence/S{sid:02}.npz'
            retained=f'evidence/S{sid:02}.bin'
            require(station['offset']==offset and station['evidence']==path and
                    station['retained']==retained and (root/retained).stat().st_size==8*station['points'],
                    'Evidence path, offset or length mismatch')
            fit=fit_station(root/path)
            require(fit['measurement_sha256']==hashes[path],'Changed navigation evidence')
            with np.load(root/path) as data:
                np.testing.assert_array_equal(data['origin'],station['xyz'])
                np.testing.assert_array_equal(data['rotation'],station['rotation'])
            t,R=correct_pose(np.array(station['xyz']),np.array(station['rotation']),fit)
            digest_xyz=hashlib.sha256()
            lines=[]
            for i in range(0,station['points'],250000):
                count=min(250000,station['points']-i)
                raw=f.read(count*12)
                require(len(raw)==count*12,'Truncated input')
                source.update(raw)
                xyz=transform(np.frombuffer(raw,'<f4').reshape(-1,3),fit)
                require(np.isfinite(xyz).all(),'Non-finite corrected measurement')
                cloud.write(xyz)
                digest_xyz.update(xyz)
                lines.append(xyz[len(xyz)//2].tolist())
            reports.append(dict(station,offset=base+offset,source_offset=offset,
                                xyz=t.tolist(),rotation=R.tolist(),fit=fit,
                                measured_sha256=hashes[retained],xyz_sha256=digest_xyz.hexdigest(),
                                lines=lines[::max(1,(len(lines)+47)//48)]))
            offset+=station['points']
            progress(f'pass {seq} S{sid:02} measured {station["points"]:,} points, correction accepted={fit["accepted"]}')
        require(not f.read(1) and source.hexdigest()==hashes['scan.ply'],'Changed PLY')
    return dict(sequence=seq,stations=reports,offset=base,points=offset,
                fixed_stage_sha256=digest(root/'fixed-stage.json'),scan_sha256=source.hexdigest())


def combine(passes,out,progress=print):
    tic=time.monotonic()
    out=Path(out)
    roots=[Path(x) for x in passes]
    require(len(roots)==2 and roots[0].resolve()!=roots[1].resolve(),'Two independent passes required')
    audited=[inspect(p,i) for i,p in enumerate(roots)]
    for key in ('seed','source_hashes','upload_sha256'):
        require(audited[0][0][key]==audited[1][0][key],'Mismatched '+key)
    count=sum(meta['points'] for _,meta,_ in audited)
    out.mkdir(exist_ok=True,parents=True)
    require(not any(out.iterdir()),'Use a fresh calibrated output directory')
    require(shutil.disk_usage(out).free>count*12+4*1024**3,'Insufficient storage for calibrated fixed PLY')
    partial=out/'scan.ply.part'
    reports=[]
    with partial.open('xb') as cloud:
        cloud.write(header(count))
        offset=0
        for seq,(path,(_,meta,hashes)) in enumerate(zip(roots,audited)):
            reports.append(stream_pass(path,seq,meta,hashes,cloud,offset,progress or (lambda _:None)))
            offset+=meta['points']
        require(cloud.tell()==len(header(count))+12*count and offset==count,'Combined size mismatch')
    partial.rename(out/'scan.ply')
    run=audited[0][1]
    acq=dict(run['acquisition'],passes=2,phase_dither=False,
             fixture_margin_m=max(r['acquisition']['fixture_margin_m'] for _,r,_ in audited))
    report=dict(run,passes=reports,stations=reports[0]['stations'],points=count,
                registration='Estimated pose and range fit on measured walls and floor',
                acquisition=acq,duration_s=2*acq['sample_time_estimate_s'],sequence=[0,1],
                status='Calibrated two-pass native measurements',calibration_wall_s=time.monotonic()-tic,
                limitations=[v for v in run['limitations'] if 'One scan' not in v]+
                            ['Unchanged physical head biases and angular phase. Two full scans. Battery margin unverified.',
                             'Evidence paths relative to individual pass roots. Navigation support from measured observations separately.'])
    save(out/'run.json',report)
    return report


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('pass0',type=Path)
    cli.add_argument('pass1',type=Path)
    cli.add_argument('out_dir',type=Path)
    a=cli.parse_args()
    combine([a.pass0,a.pass1],a.out_dir)
