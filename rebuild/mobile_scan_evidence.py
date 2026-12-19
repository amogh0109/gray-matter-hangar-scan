"""Read-only audit of fixed and mobile pose evidence. No evaluator or physics."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import numpy as np
from .engine_registration import Observation,estimate
from .mobile_scan_bundle import links,VERSION,require
from .mobile_scan_registration import deproject,world


def sha(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def fixed(root):
    # Re-solve poses from range images using the public hangar only.
    report=json.loads((root/'run.json').read_text())
    fitted={}
    for s in report['stations']:
        path=root/f"evidence/S{s['id']:02d}.npz"
        with np.load(path,allow_pickle=False) as z:
            obs=Observation(z['azimuth'],z['elevation'],z['ranges'])
            fit=estimate(obs)
            for actual,expected in [(fit.origin,z['origin']),(fit.rotation,z['rotation']),
                                    (fit.origin,s['xyz']),(fit.rotation,s['rotation'])]:
                np.testing.assert_allclose(actual,expected,rtol=0,atol=1.e-10)
            require(fit.inliers==s['planeInliers'] and abs(fit.rms_m-s['planeRmsM'])<1.e-10,
                    'Different measured calibration')
        fitted[path.name]=dict(input_sha256=sha(path),inliers=int(fit.inliers),rms_m=float(fit.rms_m))
    return dict(run=root.name,run_sha256=sha(root/'run.json'),reestimated=fitted)


def mobile(root):
    data=json.loads((root/'fusion.json').read_text())
    frames=data['frames']
    t=np.asarray([f['t'] for f in frames])
    odom=np.asarray([f['odometry'] for f in frames])
    q=np.asarray([f['estimate'] for f in frames])
    diagnostics=links(q,odom,t) if len(t)>=2 else {}
    fit=data['trajectory_fit']
    if fit.get('version')==VERSION and fit.get('accepted'):
        require(diagnostics==fit['motion'] and diagnostics['xy_flags']==diagnostics['yaw_flags']==0,
                'Motion consistency mismatch')
        require(diagnostics['max_translation_m']<.25 and diagnostics['max_rotation_rad']<.055 and
                fit['after_m']<fit['before_m'] and fit['retained_after_m']<fit['retained_before_m'],
                'Unqualified correction')
    with np.load(root/'mobile_evidence.npz',allow_pickle=False) as ev:
        pix,z,reason=ev['pixel'],ev['depth_mm'],ev['reason']
    n=0
    used=0
    with (root/'mobile.ply').open('rb') as ply:
        for _ in range(64):
            if ply.readline(4096).strip()==b'end_header':
                break
        else:
            raise ValueError('Malformed PLY')
        for f in frames:
            require(n==f['start'],'Vertex order')
            sl=slice(n,n+f['added'])
            local=deproject(pix[sl],z[sl])
            require(world(local,f['estimate']).astype('<f4').tobytes()==ply.read(12*f['added']),
                    'Mobile vertex mismatched')
            codes=reason[f['raw_start']:f['raw_start']+f['raw_count']]
            retained=f['registration'].get('used',True)
            require(not np.any(codes==(5 if retained else 0)),'View gate mismatch')
            used+=int(retained)
            n+=f['added']
        require(n==len(pix)==data['mobile_points'] and not ply.read(1),'Incorrect mobile count')
    return dict(fusion_sha256=sha(root/'fusion.json'),verified_xyz=n,exposures=len(t),
                views_used=used,trajectory_check=diagnostics)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('out',type=Path)
    args=parser.parse_args()
    report=fixed(args.root)
    if (args.root/'summary.json').is_file():
        report.update(mobile(args.root))
    report['time']=datetime.now().astimezone().isoformat()
    with args.out.open('x') as out:
        json.dump(report,out,indent=2,allow_nan=False)
    print('Verified',len(report.pop('reestimated')),'station estimates',report)
