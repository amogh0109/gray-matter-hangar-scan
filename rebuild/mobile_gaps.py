"""Measured static survey handoff. No surface completion, mesh or scoring input."""
from pathlib import Path
import json
import numpy as np
from scipy.ndimage import convolve
from scipy.spatial import cKDTree
from plyfile import PlyData
from .mobile_clearance import checked_ids

SHAPE=(400,360)
FULL=(160,144,62)
BATCH=100_000
# Grid cells are evidence summaries, never a source of output point coordinates.
PITCH=.2
MAP_PITCH=.5
OFFSET=np.array([40.,36.])
SWEEP_CENTER=.35
SWEEP_CLEARANCE=.96  # existing 0.80 m collision broad phase plus grid and motion reserve


def overhang_veto(points):
    """Exclude measured overhead returns close to the swept AMR envelope.

    Only a negative constraint. These bins can never certify free space.
    """
    high=points[(points[:,2]>=.90)&(points[:,2]<SWEEP_CENTER+SWEEP_CLEARANCE)]
    mask=np.zeros(SHAPE,bool)
    if not len(high):
        return mask
    grid=np.indices(SHAPE).reshape(2,-1).T
    probes=np.column_stack((grid*PITCH-OFFSET,np.full(len(grid),SWEEP_CENTER)))
    dist=cKDTree(high).query(probes,distance_upper_bound=SWEEP_CLEARANCE)[0]
    return (dist<SWEEP_CLEARANCE).reshape(SHAPE)


def _measured_rows(path):
    """Parse only a fixed-width header. Release the temporary map before streaming."""
    if path.suffix.lower()!='.ply':
        raise ValueError('Measured PLY required')
    ply=PlyData.read(str(path),mmap='r')
    if ply.text or ply.byte_order!='<' or [e.name for e in ply.elements]!=['vertex']:
        raise ValueError('Expected binary little-endian measured vertex PLY')
    data=ply['vertex'].data
    if data.dtype!=np.dtype([('x','<f4'),('y','<f4'),('z','<f4')]):
        raise ValueError('Expected measured XYZ float32')
    n=len(data)
    offset=path.stat().st_size-12*n
    with path.open('rb') as stream:
        if not 0<offset<65536 or not stream.read(offset).rstrip().endswith(b'end_header'):
            raise ValueError('Unexpected measured PLY extent')
    return n,offset


def _blocks(path,offset,cursor,end):
    """Read each station span sequentially using 64-bit file offsets."""
    with path.open('rb') as stream:
        stream.seek(offset+12*cursor)
        for start in range(cursor,end,BATCH):
            length=min(end-start,BATCH)
            xyz=np.fromfile(stream,dtype='<f4',count=3*length)
            if len(xyz)!=3*length:
                raise ValueError('Incomplete measured PLY')
            yield start,xyz.reshape(-1,3)


def _stations(path,total):
    meta=path.with_name('run.json')
    if not meta.exists():
        return [dict(points=total,id=0)]
    stations=json.loads(meta.read_text(encoding='utf8'))['stations']
    checked_ids(s['id'] for s in stations)
    if (sum(int(s['points']) for s in stations)!=total or
        any(int(s['points'])<0 for s in stations)):
        raise ValueError('Measured station spans do not agree with PLY')
    return stations


def _survey_noise(path):
    """Sensor characteristics recorded with the acquisition. No layout lookup."""
    meta=path.with_name('run.json')
    if meta.is_file():
        report=json.loads(meta.read_text(encoding='utf8'))
        if report.get('model')=='Leica ScanStation P40':
            noise=report.get('acquisition',{}).get('noise',{})
            keys=('angular_sigma_arcsec','range_sigma_m_10m','range_sigma_m_25m',
                  'extra_point_error_m_per_m_beyond_25','range_accuracy_m','range_accuracy_ppm')
            if not all(k in noise and np.isfinite(noise[k]) and noise[k]>=0 for k in keys):
                raise ValueError('Missing P40 noise metadata')
            return noise
    return json.loads(Path(__file__).with_name('sensors.json').read_text(encoding='utf8'))['noise']


def _support_occupancy(path,stations):
    """Physical equipment exclusion from registered optical centers only.

    Keep the known support footprint out of travel even when its returns
    were correctly rejected from the inspection PLY. Never mark cells free.
    """
    mask=np.zeros(SHAPE,bool)
    meta=path.with_name('run.json')
    if not meta.exists():
        return mask
    acq=json.loads(meta.read_text(encoding='utf8')).get('acquisition',{})
    if acq.get('support_check')!='physics-seating.json':
        return mask
    margin=float(acq['fixture_margin_m'])
    if not np.isfinite(margin) or margin<0 or len(stations)!=16:
        raise ValueError('Invalid measured support configuration')
    radius=.54+margin+PITCH/np.sqrt(2)
    for station in stations:
        eye=np.asarray(station['xyz'],float)
        if eye.shape!=(3,) or not np.isfinite(eye).all():
            raise ValueError('Invalid estimated support origin')
        if eye[2]-1.65-margin>.90:
            continue
        dx,dy=(np.arange(n)*PITCH-o-x for n,o,x in zip(SHAPE,OFFSET,eye[:2]))
        mask|=dx[:,None]**2+dy[None,:]**2<=radius**2
    return mask


def _features(count,mask,noise,pitch):
    lut=np.array([i.bit_count() for i in range(256)],np.uint8)
    views=sum(lut[(mask>>shift)&255] for shift in range(0,32,8))
    # Local spacing proxy under a one-sheet assumption. Edges, foreshortening
    # and repeated views can bias this estimate. It is never a coverage result.
    seen=count>0
    spacing=(pitch/np.sqrt(np.maximum(count,1))).astype('f4')
    neighbors=convolve(seen.astype(np.uint8),np.ones((3,)*seen.ndim,np.uint8),mode='constant')
    frontier=1.-neighbors.astype('f4')/(3**seen.ndim)
    penalty=np.nan_to_num(noise,nan=.003,posinf=.003)
    priority=(.35*np.minimum(spacing/.003,3.)+.35*np.minimum(penalty/.003,3.)+
              .6*frontier+.4/np.maximum(views,1))*np.minimum(count/3.,1.)
    return views,spacing,frontier,priority.astype('f4')


def summarize(path,out=None):
    """Stream all registered vertices by station, saving only bounded navigation indexes."""
    path=Path(path)
    n,offset=_measured_rows(path)
    stations=_stations(path,n)
    noise=_survey_noise(path)
    angular=np.deg2rad(noise['angular_sigma_arcsec']/3600.)
    count=np.zeros(SHAPE,np.uint32)
    low_mask=np.zeros(SHAPE,np.uint32)
    occupied=_support_occupancy(path,stations)
    ceiling=np.full(SHAPE,np.inf,np.float32)
    aims=np.zeros((*SHAPE,3),np.float32)
    rows=np.full(SHAPE,-1,np.int64)
    whole=np.zeros(FULL,np.uint32)
    view_mask=np.zeros(FULL,np.uint32)
    landmarks=[]
    spans=[]
    cursor=0
    for s in stations:
        sid=int(s['id'])
        flag=0 if not sid else 1<<(sid-1)
        end=cursor+int(s['points'])
        origin=np.asarray(s.get('xyz',[0,0,0]),float)
        rms=float(s.get('planeRmsM',.003))
        if not np.isfinite(origin).all() or not np.isfinite(rms):
            raise ValueError('Invalid station estimate')
        spans.append((flag,origin,rms))
        # Bounded landmark reservoir by a deterministic hash of original row IDs.
        keep=np.empty((0,3),np.float32)
        key=np.empty(0,np.uint64)
        for start,p in _blocks(path,offset,cursor,end):
            if not np.isfinite(p).all():
                raise ValueError('Non-finite return')
            cells=np.floor((p+[40.,36.,0.])/MAP_PITCH).astype(np.int32)
            valid=((cells>=0)&(cells<FULL)).all(1)
            flat=np.ravel_multi_index(cells[valid].T,FULL)
            idx,counts=np.unique(flat,return_counts=True)
            whole.ravel()[idx]+=counts.astype(np.uint32)
            view_mask.ravel()[idx]|=flag
            ids=np.flatnonzero((p[:,2]>=0.)&(p[:,2]<2.1)&(np.abs(p[:,:2])<OFFSET-.11).all(1))
            if not len(ids):
                continue
            q=p[ids]
            ij=np.rint((q[:,:2]+OFFSET)/PITCH).astype(int)
            occupied[tuple(ij[q[:,2]<.90].T)]=True
            high=(q[:,2]>=.90)&(q[:,2]<SWEEP_CENTER+SWEEP_CLEARANCE)
            np.minimum.at(ceiling,tuple(ij[high].T),q[high,2])
            ok=q[:,2]>.055
            key=np.concatenate([key,(ids[ok]+start).astype(np.uint64)*np.uint64(11400714819323198485)])
            keep=np.concatenate([keep,q[ok]])
            if len(key)>30000:
                chosen=np.argpartition(key,29999)[:30000]
                key,keep=key[chosen],keep[chosen]
            # Only reachable aims. The whole-height map above retains other returns.
            low=ok&(q[:,2]<1.84)
            xy=tuple(ij[low].T)
            np.add.at(count,xy,1)
            low_mask[xy]|=flag
            # Store the exact measured XYZ and PLY row, never a cell center.
            rows[xy]=start+ids[low]
            aims[xy]=q[low]
        landmarks.append(keep)
        cursor=end
    def uncertainty(mask,xyz):
        err=np.full(len(xyz),np.inf,dtype='f4')
        for bit,origin,rms in spans:
            at=np.flatnonzero((mask&bit)!=0)
            if not len(at):
                continue
            dist=np.linalg.norm(xyz[at]-origin,axis=1)
            radial=np.interp(dist,[10.,25.],[noise['range_sigma_m_10m'],noise['range_sigma_m_25m']])
            if 'range_accuracy_ppm' in noise:
                radial+=np.maximum(dist-25.,0)*noise['extra_point_error_m_per_m_beyond_25']
                bias=noise['range_accuracy_m']+dist*noise['range_accuracy_ppm']*1.e-6
            else:
                bias=noise['range_error_m']
            # Screening scale only. Do not add catalog total accuracy again.
            scale=np.sqrt(radial**2+2*(angular*dist)**2+rms**2+bias**2)
            err[at]=np.minimum(err[at],scale)
        return err
    low_noise=np.full(SHAPE,np.inf,dtype='f4')
    low_noise[count>0]=uncertainty(low_mask[count>0],aims[count>0])
    views,spacing,frontier,priority=_features(count,low_mask,low_noise,PITCH)
    # A measured return with several viewpoints and no observed edge gets
    # less exploration priority than a sparse or uncertain boundary.
    landmarks=np.concatenate(landmarks) if landmarks else np.empty((0,3),'f4')
    upper=np.argwhere(np.isfinite(ceiling))
    overhang=overhang_veto(np.column_stack((upper*PITCH-OFFSET,ceiling[tuple(upper.T)])))
    if out is not None:
        out=Path(out)
        out.mkdir(exist_ok=True,parents=True)
        idx=np.argwhere(whole>0)
        centers=(idx+.5)*MAP_PITCH-[40.,36.,0.]
        whole_noise=np.full(FULL,np.inf,dtype='f4')
        whole_noise[whole>0]=uncertainty(view_mask[whole>0],centers)
        wv,ws,wf,_=_features(whole,view_mask,whole_noise,MAP_PITCH)
        low=count>0
        with (out/'mobile_map.tmp').open('wb') as stream:
            np.savez_compressed(stream,measured_points=n,occupied=occupied,landmarks=landmarks,
                overhang_veto=overhang,
                cells=idx.astype('i2'),pitch_m=MAP_PITCH,counts=whole[whole>0],
                sources=view_mask[whole>0],views=wv[whole>0],spacing_m=ws[whole>0],
                uncertainty_m=whole_noise[whole>0],frontier=wf[whole>0],
                low_cells=np.argwhere(low).astype('i2'),low_counts=count[low],low_pitch_m=PITCH,
                low_sources=low_mask[low],low_rows=rows[low],low_spacing_m=spacing[low],
                low_uncertainty_m=low_noise[low],low_frontier=frontier[low])
        (out/'mobile_map.tmp').replace(out/'mobile_map.npz')
    return dict(counts=count,occupied=occupied,aims=aims,total=n,priority=priority,
                views=views,spacing=spacing,uncertainty=low_noise,frontier=frontier,
                rows=rows,landmarks=landmarks,overhang=overhang)
