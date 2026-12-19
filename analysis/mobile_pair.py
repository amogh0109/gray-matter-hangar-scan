"""Offline only. Score fixed and merged PLYs with identical surface samples."""
import argparse
import datetime
import hashlib
import json
from pathlib import Path

import numpy as np

if __package__:
    import sys
    sys.path.insert(0,str(Path(__file__).resolve().parent))
import evaluate


def sha(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream,'sha256').hexdigest()


def verify(out):
    """Check hashes, point order and independently deproject every mobile pixel."""
    out = Path(out)
    report = json.loads((out/'fusion.json').read_text(encoding='utf8'))
    for name in ('scan.ply','mobile.ply','merged.ply','mobile_evidence.npz'):
        if report['sha256'][name]!=sha(out/name):
            raise ValueError(f'SHA-256 mismatch on {name}')
    fixed,added,merged = [evaluate.read_cloud(out/name) for name in
                          ('scan.ply','mobile.ply','merged.ply')]
    if [len(fixed),len(added),len(merged)]!=[report[k+'_points'] for k in ('fixed','mobile','merged')]:
        raise ValueError('Wrong fusion totals')
    if not (np.array_equal(merged[:len(fixed)],fixed) and np.array_equal(merged[len(fixed):],added)):
        raise ValueError('Merged vertices differ from source clouds')
    with np.load(out/'mobile_evidence.npz',allow_pickle=False) as data:
        pixel,z = data['pixel'], data['depth_mm']*.001
        if 'raw_pixel' in data.files:
            reasons=data['reason']
            if (len(reasons)!=report['raw_points'] or (reasons>4).any() or
                list(report['retention'].values())!=np.bincount(reasons,minlength=5).tolist()):
                raise ValueError('Inconsistent quality gate counts')
            np.testing.assert_array_equal(data['raw_pixel'][reasons==0],pixel)
            np.testing.assert_array_equal(data['raw_depth_mm'][reasons==0],data['depth_mm'])
            prefix=0
            for frame in report['frames']:
                stop=prefix+frame['raw_count']
                if (frame['raw_start']!=prefix or
                    np.count_nonzero(reasons[prefix:stop]==0)!=frame['added']):
                    raise ValueError('Inconsistent raw measurement slice')
                prefix=stop
            if prefix!=len(reasons):
                raise ValueError('Unaccounted raw measurements')
    if not len(pixel)==len(z)==len(added):
        raise ValueError('Incomplete mobile evidence')
    fx,fy,cx,cy = report['intrinsics_px']
    width,height = report['resolution']
    near,far = report['range_m']
    if ((pixel<0)|(pixel>=width*height)|(z<near)|(z>far)).any():
        raise ValueError('Invalid pixel or depth')
    start = 0
    for frame in report['frames']:
        if frame['start']!=start:
            raise ValueError('Noncontiguous evidence')
        sl = slice(start,start+frame['added'])
        v,u = np.divmod(pixel[sl],width)
        local = np.column_stack((z[sl],z[sl]*(cx-u)/fx,z[sl]*(cy-v)/fy))+report['mount_floor_m']
        tx,ty,yaw = frame['estimate']
        c,s = np.cos(yaw),np.sin(yaw)
        recovered = np.column_stack((tx+c*local[:,0]-s*local[:,1],
                                     ty+s*local[:,0]+c*local[:,1],local[:,2]))
        np.testing.assert_allclose(recovered,added[sl],atol=3.e-6,rtol=0.)
        start += frame['added']
    if start!=len(added):
        raise ValueError('Missing frame')
    return report


def paired(out,mesh):
    out,mesh = Path(out),Path(mesh)
    report = verify(out)
    run = json.loads((out/'run.json').read_text(encoding='utf8'))
    if run['points']!=report['fixed_points']:
        raise ValueError('Wrong fixed run')
    # Reuse the project evaluator with one tolerance. It reinitializes the same
    # seed and same area-weighted sequence on each call. No spatial subdivision.
    old = evaluate.RADII_MM
    try:
        evaluate.RADII_MM = (3,)
        fixed,merged = [evaluate.evaluate(out/file,mesh,None,1_000_000,42)
                        for file in ('scan.ply','merged.ply')]
    finally:
        evaluate.RADII_MM = old
    gain = merged['coverage']['3mm']['hits']-fixed['coverage']['3mm']['hits']
    if gain<0:
        raise ValueError('Retained fixed cloud lost coverage')
    return dict(run=out.name,profile=run['profile'],mesh_sha256=sha(mesh),
                retention=report.get('retention'),trajectory_fit=report.get('trajectory_fit'),
                sha256=report['sha256'],mobile_points=report['mobile_points'],
                verified_mobile_pixels=True,fixed=fixed,merged=merged,
                additional_hits=gain,delta_percentage_points=gain/10000,
                protocol='1,000,000 identical area-weighted samples, seed 42, identity, '
                         'within 3 mm, point cutoff 100 mm. No mobile-only score.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('mesh',type=Path)
    args = parser.parse_args()
    result = paired(args.run,args.mesh)
    now = datetime.datetime.now().astimezone()
    result['time'] = now.isoformat()
    snapshot = Path(__file__).resolve().parent/'history'/(now.strftime('%Y%m%d-%H%M%S-%f-')+
                                                         'mobile-pair-'+args.run.name+'.json')
    with snapshot.open('x',encoding='utf8') as stream:
        json.dump(result,stream,indent=2,allow_nan=False)
    if result!=json.loads(snapshot.read_text(encoding='utf8')):
        raise ValueError('Failed snapshot verification')
    print(snapshot)
    print(json.dumps(result,indent=2))


if __name__=='__main__':
    main()
