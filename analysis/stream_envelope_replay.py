"""Post-run checks of stored receipt, goals, optical input, motion and JPEG playback.

No service calls, credential access, scene model or controller imports.
"""
import argparse
from collections import Counter
import hashlib
import io
import json
import os
from pathlib import Path
import re
import time

import numpy as np

os.environ['PYGAME_HIDE_SUPPORT_PROMPT']='1'
import pygame


def require(value,message):
    if not value:
        raise ValueError(message)


def sha(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def audit(root,pair):
    start=time.monotonic()
    def load(name):
        return json.loads((root/name).read_bytes())
    s,f,v=map(load,['summary.json','fusion.json','mobile.json'])
    m,p,q=map(load,['mission.json','proposal.json','request.json'])
    job=json.loads(pair.read_bytes())
    require(q['resume'] is False and q['profile']=='1/1' and
        q['source_manifest_sha256']==job['provenance']['release_sha256'] and
        q['upload_sha256']==job['mesh_sha256'] and job['run']==root.parent.name and
        q['summary_sha256']==sha(root/'summary.json')==job['provenance']['summary_sha256'],
        'Run identity mismatch')
    require(all(s[k]==h for k,h in q['outputs'].items()),'Product hash mismatch')
    require(m['stitched']==dict(points=s['merged_points'],sha256=s['merged_sha256']) and
        m['camera']==f['sensor_config'] and m['sensor_config_sha256']==s['sensor_config_sha256'] and
        m['depth_noise_profile']==f['depth_noise_profile']==q['depth_noise_profile']==s['depth_noise_profile'],
        'Mission configuration mismatch')
    for name,h in m['evidence'].items():
        file=(root/name).resolve()
        require(file.is_relative_to(root) and sha(file)==h,'Changed mission evidence')
    a=load('planner/run.json')
    require(set(a)=={'model','stations','acquisition'} and set(a['acquisition'])==
        {'noise','fixture_margin_m','support_check'} and
        all(set(station)=={'id','xyz','points','planeRmsM'} for station in a['stations']) and
        (root/'scan.ply').samefile(root/'planner/scan.ply'),'Unexpected planner metadata')
    run=load('run.json')
    require(a['stations']==[{k:x[k] for k in ('id','xyz','points','planeRmsM')}
                             for x in run['stations']],'Changed planner poses')
    goals={x['index']:x for x in p['stops']}
    require(len(goals)==len(p['stops']) and set(v['visited'])==set(goals),'Missed proposal')
    with (root/'scan.ply').open('rb') as fp:
        offset=(root/'scan.ply').stat().st_size-12*s['points']
        for g in goals.values():
            require(0<=g['row']<s['points'],'Bad row')
            fp.seek(offset+12*g['row'])
            np.testing.assert_array_equal(np.frombuffer(fp.read(12),dtype='<f4'),g['aim'])
    for step in v['replans']:
        if step['aim'] is not None:
            np.testing.assert_array_equal(step['aim'],goals[step['index']]['aim'])
        require(0<=step['time']<=step['ended']<=v['duration_s'],'Replan clock mismatch')
    trace=v['sweep']['trace']
    require(sha(root/'mobile-physics-motion.bin')==trace['sha256']==s['physics_sha256'],
            'Trace digest mismatch')
    data=np.fromfile(root/'mobile-physics-motion.bin',dtype=[('state','<f8',(9,)),('code','u1')])
    require(len(data)==trace['rows']==v['sweep']['intervals']+1 and
        np.all(np.isfinite(data['state'])) and (np.diff(data['state'][:,0])>0).all() and
        data['code'][0]==0 and np.isin(data['code'][1:],[1,2]).all(),'Motion trace discrepancy')
    seats=[]
    for key in ('physics-seating.json','mobile-physics-seating.json'):
        seat=load(key)
        require(seat['verified'] and not seat['collisions'] and len(seat['planned_seating'])==48,
                'Seat verification failed')
        seats.append(dict(file=key,sha256=sha(root/key),raw=len(seat['raw_events']),planned=48))
    require(not v['collisions'] and not v['hull_stops'] and not run['collisions'],'Contact or stop')
    frames=f['frames']
    require(len(frames)==f['frame_count'] and all(x['forced'] for x in frames),'Missing stop')
    for i,x in enumerate(frames):
        nav=v['trajectory'][round(x['t']*10)]
        require(abs(nav['time']-x['t'])<1e-5 and x['depth_file']==f'depth/{i:05d}.npy',
                'Invalid exposure time or path')
        np.testing.assert_allclose(nav['estimated'],x['odometry'],atol=5.1e-6,rtol=0)
        require(x['registration']['used'] or x['added']==0,'Unverified pose used')
    fields=('rays','valid','foreground','outside_fusion_gate','gst_rejected','added')
    totals={k:sum(x[k] for x in frames) for k in fields}
    loss={k:sum(x['depth_losses'][k] for x in frames) for k in frames[0]['depth_losses']}
    require(sum(loss.values())+totals['valid']==totals['rays'] and
            totals['foreground']==sum(f['retention'].values()) and
            totals['added']==s['mobile_points'],'Incomplete exposure count')
    cam=load('camera/index.json')
    require(cam['variant']=='D435f' and len(cam['frames'])==s['camera_frames'],'Camera mismatch')
    prev=-1
    hashes=set()
    stream=hashlib.sha256()
    for frame in cam['frames']:
        require(prev<frame['t']<=v['duration_s'] and re.fullmatch(r'frame-\d+-\d+us\.jpg',frame['file']),
                'Invalid camera frame')
        prev=frame['t']
        raw=(root/'camera'/frame['file']).read_bytes()
        require(raw.startswith(b'\xff\xd8') and raw.endswith(b'\xff\xd9') and
             pygame.image.load(io.BytesIO(raw),'frame.jpg').get_size()==(cam['width'],cam['height']),
             'Invalid image')
        h=hashlib.sha256(raw).digest()
        hashes.add(h)
        stream.update(h)
    return dict(run=job['run'],pair_sha256=sha(pair),receipt_sha256=sha(root/'request.json'),
        summary_sha256=sha(root/'summary.json'),mission_files_checked=len(m['evidence']),
        output_hashes_checked=len(q['outputs']),aims=len(goals),replans=len(v['replans']),
        trace_rows=len(data),trace_codes=dict(Counter(map(int,data['code']))),seats=seats,
        captures=len(frames),valid_poses=sum(x['registration']['used'] for x in frames),
        totals=totals,loss=loss,retention=f['retention'],backend=sorted({x['backend'] for x in frames}),
        camera_decode=len(cam['frames']),distinct_jpegs=len(hashes),camera_sha256_chain=stream.hexdigest(),
        first_s=cam['frames'][0]['t'],last_s=prev,clock_s=round(time.monotonic()-start,3))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for item in ('root','pair','output'):
        p.add_argument(item,type=Path)
    args=p.parse_args()
    result=audit(args.root.resolve(),args.pair)
    text=json.dumps(result,allow_nan=False,indent=2)
    with args.output.open('x') as f:
        f.write(text)
    require(json.loads(args.output.read_bytes())==json.loads(text),'Receipt mismatch')
    print(text)
