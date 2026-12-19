"""Controlled registration replay. Reads measurement evidence and odometry only."""
import argparse
import json
from pathlib import Path
import shutil
import time

import numpy as np

from .mobile_scan import MobileScanner,digest,write_ply,merge_stream
from .mobile_scan_registration import Alignment,deproject,world
from .mobile_scan_refine import Overlap
from scipy.spatial import cKDTree


def optical_record(scanner,fusion,old,frame):
    """Keep immutable optical provenance even when re-running only the pose fit."""
    if scanner.noise_profile!=fusion.get('depth_noise_profile'):
        raise ValueError('Replay depth selection differs from capture')
    if scanner.noise_profile and scanner.sensor!=fusion['sensor_config']:
        raise ValueError('Replay sensor calibration differs from capture')
    for key in ('projector_excluded','gst_rejected','depth_losses','outside_fusion_gate'):
        if key in old:
            frame[key]=old[key]
    if scanner.noise_profile and not all(k in frame for k in
            ('depth_losses','projector_excluded','outside_fusion_gate')):
        raise ValueError('Missing optical ledger')


def old_solver(scanner,previous):
    """Independent old per-frame estimator, same observations as the joint fit."""
    alignment=Alignment(scanner.fixed)
    cloud=[]
    for f,p,z in zip(scanner.frames,scanner.raw_pixel,scanner.raw_depth,strict=True):
        local=deproject(p,z)
        pose,info=alignment.fit(local,np.asarray(f['odometry'],float))
        f['estimate'],f['registration']=pose.tolist(),info
        cloud.append(world(local,pose).astype('<f4'))
    dest=scanner.out
    write_ply(dest/'mobile.ply',*cloud)
    merge_stream(dest,scanner.offset,scanner.fixed_n+scanner.n,cloud)
    p=np.concatenate(scanner.raw_pixel)
    z=np.concatenate(scanner.raw_depth)
    np.savez(dest/'mobile_evidence.npz',pixel=p,depth_mm=z,raw_pixel=p,raw_depth_mm=z,
             reason=np.zeros(len(z),np.uint8))
    result=dict(previous,frames=scanner.frames,mobile_points=len(p),raw_points=len(p),
                merged_points=len(p)+scanner.fixed_n,
                provenance='Replay of original foreground pixels with previous independent ICP solver.',
                retention=dict(retained=len(p),insufficient_support=0,depth_disagreement=0,
                               unstable_neighborhood=0,point_budget=0),
                trajectory_fit=dict(method='previous per-frame ICP'),
                sha256={name:digest(dest/name) for name in
                        ('scan.ply','mobile.ply','merged.ply','mobile_evidence.npz')})
    return result


def diagnostic(scanner):
    """Comparable audit, including unsupported matches at the 90 mm cap."""
    xyz=scanner.fixed[scanner.fixed[:,2]<2.4].astype(float)
    tree=cKDTree(xyz)
    residuals=[]
    for f,p,z in zip(scanner.frames,scanner.raw_pixel,scanner.raw_depth,strict=True):
        if len(p)<40:
            continue
        op=Overlap(xyz,tree,np.asarray(f['odometry']),deproject(p,z))
        if len(op.fixed)>=15:
            residuals.extend(op.audit(np.asarray(f['estimate'])))
    return dict(count=len(residuals),mean_m=float(np.mean(residuals)) if residuals else None)


def same_pixels(source,out):
    """Re-register only. Use saved measured foreground, retention and noisy priors."""
    start=time.perf_counter()
    source=source.resolve()
    data=json.loads((source/'fusion.json').read_text(encoding='utf8'))
    out.mkdir(parents=True,exist_ok=False)
    (out/'depth').mkdir()
    for name in ('scan.ply','mobile_evidence.npz'):
        if digest(source/name)!=data['sha256'][name]:
            raise ValueError('Changed source measurements')
    # Same volume, link only immutable data. All new outputs stay in out.
    (out/'scan.ply').hardlink_to(source/'scan.ply')
    shutil.copyfile(source/'run.json',out/'run.json')
    scanner=MobileScanner(None,None,out)
    with np.load(source/'mobile_evidence.npz',allow_pickle=False) as ev:
        p,z,reason=ev['raw_pixel'],ev['raw_depth_mm'],ev['reason']
    for old in data['frames']:
        frame={k:old[k] for k in ('t','forced','rays','valid','foreground','stride',
            'detail_stride','odometry','raw_start','raw_count','start','added',
            'depth_file','depth_sha256','backend')}
        optical_record(scanner,data,old,frame)
        if digest(source/frame['depth_file'])!=frame['depth_sha256']:
            raise ValueError('Changed source depth')
        (out/frame['depth_file']).hardlink_to(source/frame['depth_file'])
        frame.update(estimate=frame['odometry'],registration=dict(method='odometry'))
        i=frame['raw_start']
        sl=slice(i,i+frame['raw_count'])
        use=reason[sl]==0
        scanner.frames.append(frame)
        scanner.raw_pixel.append(p[sl])
        scanner.raw_depth.append(z[sl])
        scanner.reasons.append(reason[sl])
        scanner.pixel.append(p[sl][use])
        scanner.depth.append(z[sl][use])
        scanner.n+=int(use.sum())
        scanner.dense+=1
    result=scanner.close(windows=True)
    if result['sha256']['mobile_evidence.npz']!=data['sha256']['mobile_evidence.npz']:
        raise ValueError('Replay changed observations or retention')
    result.update(source_run=source.name,replay_mode='windowed ICP, frozen pixels',
                  source_fusion_sha256=digest(source/'fusion.json'),
                  replay_wall_s=round(time.perf_counter()-start,3))
    (out/'fusion.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
    print(json.dumps(dict(fit=result['trajectory_fit'],retention=result['retention'],
                          wall_s=result['replay_wall_s']),indent=2))


def replay(source,out,*,filter_depth,previous_solver=False):
    source,out=Path(source),Path(out)
    previous=json.loads((source/'fusion.json').read_text(encoding='utf8'))
    for file in ('scan.ply','mobile_evidence.npz'):
        if previous['sha256'][file]!=digest(source/file):
            raise ValueError('Input evidence hash mismatch')
    out.mkdir(parents=True,exist_ok=False)
    for name in ('run.json','scan.ply'):
        shutil.copyfile(source/name,out/name)
    scanner=MobileScanner(None,None,out)
    with np.load(source/'mobile_evidence.npz',allow_pickle=False) as evidence:
        raw='raw_pixel' in evidence
        pixel=evidence['raw_pixel' if raw else 'pixel']
        depth=evidence['raw_depth_mm' if raw else 'depth_mm']
    for old in previous['frames']:
        start=old['raw_start' if raw else 'start']
        n=old['raw_count' if raw else 'added']
        if n!=old['foreground']:
            raise ValueError('A candidate was unavailable in measurement archive')
        sl=slice(start,start+n)
        frame={k:old[k] for k in ('t','forced','rays','valid','foreground','stride',
                                  'detail_stride','odometry')}
        optical_record(scanner,previous,old,frame)
        if scanner.noise_profile:
            expected=f'depth/{len(scanner.frames):05d}.npy'
            if old['depth_file']!=expected or digest(source/expected)!=old['depth_sha256']:
                raise ValueError('Changed archived exposure')
            (out/'depth').mkdir(exist_ok=True)
            shutil.copyfile(source/expected,out/expected)
            frame.update(depth_file=expected,depth_sha256=old['depth_sha256'],backend=old['backend'])
        frame.update(estimate=frame['odometry'],registration=dict(method='odometry'))
        scanner._stage(frame,pixel[sl],depth[sl],filter_depth=filter_depth)
    result=old_solver(scanner,previous) if previous_solver else scanner.close()
    mode='previous ICP' if previous_solver else ('joint with quality' if filter_depth else 'joint only')
    result.update(replay_mode=mode,source_run=source.name,
                  source_evidence_sha256=previous['sha256']['mobile_evidence.npz'],
                  common_alignment_check=diagnostic(scanner))
    (out/'fusion.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
    with np.load(out/'mobile_evidence.npz',allow_pickle=False) as evidence:
        np.testing.assert_array_equal(evidence['raw_pixel'],pixel)
        np.testing.assert_array_equal(evidence['raw_depth_mm'],depth)
    print(json.dumps(dict(source=source.name,mode=mode,audit=result['common_alignment_check'],
                          fit=result['trajectory_fit'],retention=result['retention'])))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path)
    parser.add_argument('out',type=Path)
    modes=parser.add_mutually_exclusive_group()
    modes.add_argument('--quality',action='store_true')
    modes.add_argument('--previous',action='store_true')
    modes.add_argument('--same-pixels',action='store_true')
    args=parser.parse_args()
    if args.same_pixels:
        same_pixels(args.source,args.out)
    else:
        replay(args.source,args.out,filter_depth=args.quality,previous_solver=args.previous)
