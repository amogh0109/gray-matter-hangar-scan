"""Sensor reconstruction from saved observations. No simulator or reference mesh."""
import hashlib
from pathlib import Path
import json
import numpy as np


def check(ok,msg):
    if not ok:
        raise ValueError(msg)


def sha(file):
    with file.open('rb') as fp:
        return hashlib.file_digest(fp,'sha256').hexdigest()


def get(root,relative):
    file=(root/relative).resolve()
    check(file.is_relative_to(root),'Unsafe evidence location')
    return file


def read(file):
    return json.loads(file.read_text(encoding='utf8'))


class Compare:
    """Consume a sequence of XYZ blocks with arbitrary chunk boundaries."""
    def __init__(self,root,sources):
        from stream_eval import blocks
        self.stream=(a for file in sources for a in blocks(get(root,file['file'])))
        self.block=np.empty((0,3))
        self.n=0

    def add(self,p):
        while len(p):
            if not len(self.block):
                self.block=next(self.stream,None)
                check(self.block is not None,'Evidence exceeds cloud')
            n=min(len(self.block),len(p))
            check(np.allclose(self.block[:n],p[:n],rtol=0,atol=3.e-6),
                  f'XYZ evidence mismatch after {self.n} vertices')
            p,self.block=p[n:],self.block[n:]
            self.n+=n

    def finish(self):
        check(not len(self.block) and next(self.stream,None) is None,'Extra cloud vertices')
        return self.n


def native_records(path,n):
    dtype=np.dtype([('index','<u4'),('distance','<f4')])
    check(path.stat().st_size==n*dtype.itemsize,'Retained ray count mismatch')
    with path.open('rb') as fp:
        for start in range(0,n,200000):
            rows=np.fromfile(fp,dtype,count=min(n-start,200000))
            yield rows['index'],rows['distance']


def station_metadata(run):
    ids=[s['id'] for s in run['stations']]
    check(ids and len(ids)==len(set(ids)) and all(type(i) is int and i>0 and i!=10 for i in ids),
          'Duplicate, invalid or retired station')
    check(len(ids)<=20,'Too many fixed heads')
    check(ids==run.get('installed_ids',ids),'Installed IDs differ from measurement order')
    inverted=[s['id'] for s in run['stations'] if s['inverted']]
    check(sorted(inverted)==sorted(run.get('inverted_ids',inverted)),'Inverted IDs disagree')
    for s in run['stations']:
        check(bool(s['inverted'])==(s['rotation'][2][2]<0),'Estimated inversion disagrees')
    return ids


def native_grid(root,run):
    """Reproduce nominal directions only. No simulator calls or physical extrinsics.

    A new non-FARO raster must provide the actual angular vectors in radians
    and its physical range bounds. This verifies arithmetic, not product eligibility.
    """
    fmt=run['evidence_format']
    cols,rows=fmt['columns'],fmt['rows']
    check(type(cols) is int and type(rows) is int and 0<cols<=1_000_000 and
          0<rows<=1_000_000 and cols*rows<=2**32,'Unsupported unsigned ray index')
    acq=run['acquisition']
    check([cols,rows]==acq['physical_grid'] and acq['rays_per_station']==cols*rows
          and acq['stride']==1,'Native raster metadata mismatch')
    if run['model']=='FARO Focus Premium 200':
        check((cols,rows)==(40960,17067) and fmt['elevation_start_deg']==-60,
              'Unknown FARO resolution or FOV')
        step=2*np.pi/cols
        a=np.arange(cols)*step
        e=np.deg2rad(fmt['elevation_start_deg'])+(np.arange(rows)+.5)*step
        limits=.5,150.
    elif run['model']=='Leica ScanStation P40':
        check((cols,rows)==(80555,32446) and
              list(fmt.get('range_m',[.4,120]))==[.4,120] and
              all(not s['inverted'] for s in run['stations']),
              'Unexpected P40 configuration')
        with np.load(get(root,run['stations'][0]['evidence']),allow_pickle=False) as nav:
            a,e=nav['full_azimuth'],nav['full_elevation']
        pitch=2*np.pi/cols
        check(a.shape==(cols,) and e.shape==(rows,) and
              np.max(np.abs(a))<=2*np.pi and -np.deg2rad(55)-pitch<=e.min() and
              e.max()<=np.pi/2+pitch and
              np.allclose(np.diff(np.unwrap(a)),pitch,rtol=0,atol=1.e-9) and
              np.allclose(np.diff(e),pitch,rtol=0,atol=1.e-9),'Invalid P40 nominal vectors')
        limits=.4,120.
    else:
        check('angles_file' in fmt and 'range_m' in fmt,'Missing angular evidence')
        file=get(root,fmt['angles_file'])
        check(sha(file)==fmt['angles_sha256'],'Angular vector digest mismatch')
        with np.load(file,allow_pickle=False) as angles:
            a,e=angles['azimuth'],angles['elevation']
        check(a.shape==(cols,) and e.shape==(rows,) and
              np.isfinite(a).all() and np.isfinite(e).all() and
              np.max(np.abs(a))<=2*np.pi and np.max(np.abs(e))<=np.pi/2,
              'Invalid angular vectors')
        limits=fmt['range_m']
        check(len(limits)==2 and 0<limits[0]<limits[1]<np.inf,'Invalid range specification')
    return a,e,limits


def fixed(root,sources,run):
    station_metadata(run)
    stream=Compare(root,sources)
    fmt=run.get('evidence_format')
    near,far=.5,150.
    if fmt:
        a,e,(near,far)=native_grid(root,run)
    for station in run['stations']:
        origin=np.array(station['xyz'])
        rotation=np.array(station['rotation'])
        check(rotation.shape==(3,3) and np.allclose(rotation.T@rotation,np.eye(3),atol=1.e-7)
              and np.linalg.det(rotation)>0,'Invalid fitted pose')
        count=station['points']
        check(station.get('offset',stream.n)==stream.n,'Wrong station order')
        with np.load(get(root,station['evidence']),allow_pickle=False) as nav:
            np.testing.assert_allclose(nav['origin'],origin,rtol=0,atol=1.e-9)
            np.testing.assert_allclose(nav['rotation'],rotation,rtol=0,atol=1.e-9)
            if fmt:
                step=fmt['navigation_index_stride']
                check(step>0 and nav['index_stride']==step,'Invalid navigation stride')
                if run['model']=='Leica ScanStation P40':
                    np.testing.assert_array_equal(nav['full_azimuth'],a)
                    np.testing.assert_array_equal(nav['full_elevation'],e)
                pick=slice(step//2,None,step)
                np.testing.assert_allclose(nav['azimuth'],a[pick],rtol=0,atol=1.e-9)
                np.testing.assert_allclose(nav['elevation'],e[pick],rtol=0,atol=1.e-9)
                records=native_records(get(root,station['retained']),count)
            else:
                a,e=nav['azimuth'],nav['elevation']
                ix=nav['selected']
                records=[(ix,nav['ranges'].ravel()[ix])]
        cos_a,sin_a,cos_e,sin_e=np.cos(a),np.sin(a),np.cos(e),np.sin(e)
        last=-1
        begin=stream.n
        for ix,d in records:
            if not len(ix):
                continue
            check(ix[0].item()>last and ix[-1].item()<len(a)*len(e) and (ix[1:]>ix[:-1]).all(),
                  'Unordered or invalid retained ray')
            last=ix[-1].item()
            check(np.all((d>=near)&(d<=far)),'Invalid scanner range')
            i,j=np.divmod(ix,len(e))
            horizontal=d*cos_e[j]
            local=np.column_stack((horizontal*cos_a[i],horizontal*sin_a[i],d*sin_e[j]))
            stream.add((local@rotation.T+origin).astype('<f4'))
        check(stream.n-begin==count,'Station count mismatch')
    check(stream.n==run['points'],'Fixed vertex count mismatch')
    return stream.finish()


def camera_identity(root,fusion):
    """Check optical SKU consistency separately from all reference calculations."""
    report=root/'run.json'
    scan=read(report) if report.exists() else {}
    selected=scan.get('mobile_profile')
    version=scan.get('depth_noise_profile')
    if 'depth_noise_profile' in scan or 'depth_noise_profile' in fusion:
        check(version==fusion.get('depth_noise_profile')=='d435f-envelope-v1' and
              selected=='rbkairos-safety-d435f','Invalid noise model selection')
    key=fusion.get('mobile_profile')
    check(selected is None or selected==key,'Fixed and mobile profile mismatch')
    if key is None:
        check('D435f' not in fusion.get('sensor',''),'Missing filtered camera profile')
        return
    variants={'rbkairos-reference-d435':'D435','rbkairos-safety-d435f':'D435f'}
    config=fusion['sensor_config']
    check(config.get('noise_model')==version,'Undeclared noise model')
    if version:
        encoded=json.dumps(config,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
        check(hashlib.sha256(encoded).hexdigest()==fusion['sensor_config_sha256']==
              'b530c265e1cfc058e5737789d575d1470538014185d446828990506166d7143e',
              'Changed D435f envelope configuration')
        check(fusion['sigma_floor_m'] is None and fusion['sigma_ratio']==.02 and
              fusion['assumed_dropout']==.009397,'Wrong envelope metadata')
        for frame in fusion['frames']:
            losses=frame['depth_losses']
            check(set(losses)=={'no_hit_or_outside','stereo','projector','stochastic','invalid_z16'}
                  and all(type(v) is int and v>=0 for v in losses.values())
                  and losses['projector']==frame['projector_excluded']
                  and sum(losses.values())+frame['valid']==frame['rays']==1280*720
                  and 0<=frame['outside_fusion_gate']<=frame['valid'],'Wrong depth ledger')
    check(key in variants and config['variant']==variants[key] and config['model']==fusion['sensor'],
          'Camera profile mismatch')
    check(fusion['resolution']==config['resolution']==[1280,720] and
          fusion['range_m']==config['range_m']==([.28,3.] if version else [.3,3.]) and
          fusion['fov_deg']==config['fov_deg']==[87,58] and fusion['baseline_m']==.05,
          'Invalid native camera geometry')
    if config['variant']=='D435f':
        check(config['filter']['name']=='CLAREX NIR-75N' and
              config['optical']['assumed_mount_floor_m']==fusion['mount_floor_m'] and
              config['optical']['projector_right_of_left_m']==.029,'Wrong filtered optical path')
        counts=[f['projector_excluded'] for f in fusion['frames']]
        check(sum(counts)==fusion['projector_excluded'] and
              all(type(n) is int and 0<=n<=f['rays']-f['valid']
                  for n,f in zip(counts,fusion['frames'])),'Projector exclusion count mismatch')


def mobile(root,sources,fusion,*,depth_root=None):
    stream=Compare(root,sources)
    if depth_root is None:
        depth_root=root
    camera_identity(depth_root,fusion)
    path=root/'mobile_evidence.npz'
    check(sha(path)==fusion['sha256'][path.name],'Mobile evidence digest mismatch')
    w,h=fusion['resolution']
    near,far=np.array(fusion['range_m'])*1000
    fx,fy,cx,cy=fusion['intrinsics_px']
    with np.load(path,allow_pickle=False) as ev:
        pixel,z=ev['pixel'],ev['depth_mm']
        check(len(pixel)==len(z)==fusion['mobile_points'],'Mobile evidence size')
        raw='reason' in ev.files
        if raw:
            orig,depth,reason=ev['raw_pixel'],ev['raw_depth_mm'],ev['reason']
            check(len(depth)==len(orig)==len(reason)==fusion['raw_points'],'Raw depth size')
            keys=['retained','insufficient_support','depth_disagreement',
                  'unstable_neighborhood','point_budget']
            if 'pose_uncertain' in fusion['retention']:
                keys.append('pose_uncertain')
            check(set(keys)==set(fusion['retention']) and
                  np.bincount(reason,minlength=len(keys)).tolist()==[fusion['retention'][k] for k in keys],
                  'Invalid retention counts')
        raw_start=0
        images=0
        for frame in fusion['frames']:
            start=frame['start']
            check(start==stream.n,'Unordered mobile frame')
            sl=slice(start,start+frame['added'])
            if raw:
                check(raw_start==frame['raw_start'],'Noncontiguous raw depth')
                raw_slice=slice(raw_start,raw_start+frame['raw_count'])
                keep=reason[raw_slice]==0
                p,d=orig[raw_slice],depth[raw_slice]
                check(np.array_equal(p[keep],pixel[sl]) and np.array_equal(d[keep],z[sl]),
                      'Raw and selected observations disagree')
                raw_start+=len(p)
            else:
                p,d=pixel[sl],z[sl]
            check(((p>=0)&(p<w*h)&(d>=near)&(d<=far)).all(),'Invalid depth input')
            if 'depth_file' in frame:
                file=get(depth_root,frame['depth_file'])
                check(sha(file)==frame['depth_sha256'],'Depth image digest mismatch')
                grid=np.load(file,allow_pickle=False,mmap_mode='r')
                check(grid.shape==(h,w) and grid.dtype==np.uint16 and
                      frame['rays']==w*h and frame['stride']==1 and
                      np.count_nonzero(grid)==frame['valid'],'Wrong native frame')
                check(np.array_equal(grid.ravel()[p],d),'Depth image does not support raw pixels')
                images+=1
            v,u=np.divmod(pixel[sl],w)
            r=z[sl]*.001
            xyz=np.column_stack((r,r*(cx-u)/fx,r*(cy-v)/fy))+fusion['mount_floor_m']
            tx,ty,yaw=frame['estimate']
            c,s=np.cos(yaw),np.sin(yaw)
            stream.add(np.column_stack((tx+c*xyz[:,0]-s*xyz[:,1],
                                        ty+s*xyz[:,0]+c*xyz[:,1],xyz[:,2])))
        if raw:
            check(raw_start==len(orig),'Incomplete raw depth provenance')
    return stream.finish(),images


def audit(root,result):
    run=read(root/'run.json')
    by_role=lambda role:[record for record in result['sources'] if record['role']==role]
    fixed_n=fixed(root,by_role('fixed'),run)
    mobile_n=images=0
    if by_role('mobile'):
        fusion=read(root/'fusion.json')
        for record in result['sources']:
            if record['file'] in fusion['sha256']:
                check(record['sha256']==fusion['sha256'][record['file']],'Changed cloud hash')
        if 'merged_sha256' in result:
            check(result['merged_sha256']==fusion['sha256']['merged.ply'],'Merged hash mismatch')
        mobile_n,images=mobile(root,by_role('mobile'),fusion)
        check(fixed_n==fusion['fixed_points'] and fixed_n+mobile_n==fusion['merged_points'],
              'Fusion totals mismatch')
    return dict(fixed_reconstructed=fixed_n,mobile_reconstructed=mobile_n,
                full_depth_images=images,profile=run.get('profile'),
                model=run.get('model'),grid=run.get('acquisition',{}).get('physical_grid'),
                station_files_sha256={s['evidence']:sha(get(root,s['evidence']))
                                      for s in run['stations']},
                installed_ids=station_metadata(run),layout=run.get('layout'),
                sequence=run.get('sequence',0))
