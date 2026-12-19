"""Offline checks of simulated noise from sealed navigation and depth images.

Only the known building planes, nominal angles, measured pose estimates and
recorded ranges are used. No object, physics, simulator RNG or scoring data.
"""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import igl
import numpy as np
from scipy.optimize import nnls


def digest(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def require(value):
    if not value:
        raise ValueError('Inconsistent sensor evidence')


ARC=np.pi/648000.


def differential(observation,columns,rows,building=None):
    """Fit radial and angular variance factors to paired, near-planar measurements.

    A plane-normal residual at measured range r has sensitivities n.u, r*n.du/da,
    r*n.du/de. Difference neighboring residuals to cancel slow pose and offset
    errors. Use disjoint pairs. Retain a broad gate to reject other surfaces.
    """
    a=observation['azimuth'][columns]
    e=observation['elevation'][rows]
    r=observation['ranges'][columns,rows].astype(float)
    ca,sa,ce,se=np.cos(a),np.sin(a),np.cos(e),np.sin(e)
    d=np.stack([ca*ce,sa*ce,se],axis=-1)
    da=np.stack([-sa*ce,ca*ce,np.zeros_like(a)],axis=-1)
    de=np.stack([-ca*se,-sa*se,ce],axis=-1)
    R=observation['rotation']
    origin=observation['origin']
    world=d@R.T
    p=world*r[:,:,None]+origin
    margins=np.stack([p[:,:,0]-40.,p[:,:,0]+40.,p[:,:,1]-36.,p[:,:,1]+36.,p[:,:,2]],axis=2)
    label=np.abs(margins).argmin(axis=-1)
    residual=np.take_along_axis(margins,label[:,:,None],axis=-1)[:,:,0]
    axis=label//2
    valid=((abs(residual)<.04)&np.isfinite(r)&(r>1.)&(r<100.)).all(axis=1)
    valid&=(label[:,0]==label[:,1])
    def on_normal(local):
        return np.take_along_axis(local@R.T,axis[:,:,None],axis=-1)[:,:,0]
    slope=.0001/40
    nominal=.0004+slope*np.maximum(r-10.,0.)
    base=on_normal(d)
    predicted=np.stack([nominal*base,8*ARC*r*on_normal(da),8*ARC*r*on_normal(de)],axis=-1)
    # Heteroscedastic least squares on the squared difference. Weights
    # do not force agreement. The three nonnegative multipliers are free.
    x=np.sum(predicted[valid]**2,axis=1)
    diff=np.diff(residual[valid],axis=1).ravel()
    variance=x.sum(1)
    terms=x/variance[:,None],diff*diff/variance
    if building is None:
        return terms
    # Resolve which nominal rays really intersect the selected plane in the
    # public building. A simple distance gate also admits edges, stair treads
    # and soffits close to the walls. No object model is loaded.
    tree,v,f=building
    rays=world[valid].reshape(-1,3)
    face,_,_=tree.intersect_ray_first(v,f,np.tile(origin,(len(rays),1)),rays)
    labels=label[valid].ravel()
    target=np.array([40.,-40.,36.,-36.,0.])[labels]
    tri=v[f[face]]
    projected=np.take_along_axis(tri,(labels//2)[:,None,None],axis=2)[:,:,0]
    plane=(face>=0)&(np.abs(projected-target[:,None])<1.e-5).all(1)
    both=plane.reshape(-1,2).all(1)
    return terms,both


def p40(root,metadata,building=None):
    rng=np.random.default_rng(81297)
    terms=[]
    names=[]
    omitted=extreme=0
    for s in metadata['stations']:
        file=root/s['evidence']
        with np.load(file,allow_pickle=False) as obs:
            az,el=obs['azimuth'],obs['elevation']
            require(np.array_equal(obs['origin'],s['xyz']) and np.array_equal(obs['rotation'],s['rotation']))
            # 32k disjoint adjacent elevation pairs, independent of object identity.
            size=len(az)*(len(el)//2)
            i,j=np.divmod(rng.choice(size,32000,replace=False),len(el)//2)
            c=np.repeat(i[:,None],2,axis=1)
            v=2*j[:,None]+np.array([0,1])
            value=differential(obs,c,v,building)
            if building is not None:
                (x,y),mask=value
                omitted+=int((~mask).sum())
                extreme+=int(((~mask)&(y>25)).sum())
                value=x[mask],y[mask]
            terms.append(value)
            names.append(digest(file))
    def fit(batch):
        x,y=[np.concatenate(z) for z in zip(*batch)]
        a=np.sqrt(nnls(x,y)[0])
        return dict(pairs=len(y),range_10m_mm=.4*a[0],range_50m_mm=.5*a[0],
                    azimuth_arcsec=8*a[1],elevation_arcsec=8*a[2],
                    standardized_rms=np.sqrt(y.mean()),design_condition=float(np.linalg.cond(x)))
    pooled=fit(terms)
    x,y=[np.concatenate(z) for z in zip(*terms)]
    # Companion robust diagnostic. Bin by *predicted* variance contribution
    # rather than measured residual. Keep every observation in the raw fit.
    groups=(x[:,:2]*10).astype(int)@[11,1]
    design,values=[],[]
    for j in np.unique(groups):
        mask=groups==j
        weight=np.sqrt(mask.sum())
        design.append(x[mask].mean(0)*weight)
        values.append(np.median(y[mask])*weight/.6744897501960817**2)
    coeff=np.sqrt(nnls(np.array(design),values)[0])
    pooled.update(absolute_standardized_quantiles_50_95_99_999=np.percentile(
                  np.sqrt(y),[50,95,99,99.9]).tolist(),over_five_scales=int((y>25).sum()),
                  over_five_energy_fraction=float(y[y>25].sum()/y.sum()),
                  robust_companion=dict(range_10m_mm=.4*coeff[0],range_50m_mm=.5*coeff[0],
                                     azimuth_arcsec=8*coeff[1],elevation_arcsec=8*coeff[2]))
    loo=[fit(terms[:i]+terms[i+1:]) for i in range(len(terms))]
    variation={k:[min(q[k] for q in loo),max(q[k] for q in loo)] for k in
               ('range_10m_mm','range_50m_mm','azimuth_arcsec','elevation_arcsec')}
    return dict(nav_sha256=names,estimate=pooled,leave_one_head_out_extrema=variation,
                rejected_off_plane_pairs=omitted,rejected_off_plane_above_5sigma=extreme,
                caveat='Fits one scale times the assumed range curve. Does not validate independent '
                       'range dependence, common bias, scale, absolute accuracy or material response.')


def d435(root,fusion):
    frames=fusion['frames']
    pairs=[]
    for f,g in zip(frames,frames[1:]):
        if f['odometry']!=g['odometry']:
            continue
        imgs=[]
        for h in (f,g):
            path=root/h['depth_file']
            require(digest(path)==h['depth_sha256'])
            image=np.load(path,allow_pickle=False)
            require(image.shape==(720,1280) and image.dtype==np.uint16)
            imgs.append(image[72:-72,128:-128].astype(float))
        a,b=imgs
        center=.5*(a+b)
        valid=(a>0)&(b>0)&(center>=400)&(center<=1900)
        z=center[valid]
        diff=(a[valid]-b[valid])/(np.sqrt(2.)*z)
        if not len(z):
            continue
        spatial=[]
        for m in imgs:
            # Horizontal second differences cancel the local first derivative.
            # Curvature, occlusion boundaries and spatial correlation can bias this proxy.
            c=m[:,1:-1]
            use=(c>=400)&(c<=1900)&(m[:,:-2]>0)&(m[:,2:]>0)
            t=np.diff(m,n=2,axis=1)[use]/(np.sqrt(6.)*c[use])
            spatial.append(float(np.median(abs(t-np.median(t)))/.67448975*100))
        pairs.append(dict(seconds=[f['t'],g['t']],common_pixels=len(z),
                    temporal_std_pct=float(np.std(diff)*100),
                    temporal_mad_sigma_pct=float(np.median(abs(diff-np.median(diff)))/.67448975*100),
                    single_frame_spatial_mad_sigma_pct=spatial))
    return dict(identical_odometry_pairs=pairs,
                caveat='Matched pixel diagnostic only, central 80% and mean 0.4 to 1.9 m to '
                       'avoid range clipping. No factory target or verified static pose.')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    p.add_argument('out',type=Path)
    args=p.parse_args()
    root=args.root
    summary=json.loads((root/'summary.json').read_text())
    require(digest(root/'fusion.json')==summary['fusion_sha256'] and
            digest(root/'run.json')==summary['run_sha256'])
    building=Path(__file__).resolve().parents[1]/'public/models/Hangar_model.stl'
    v,f=igl.read_triangle_mesh(str(building))
    tree=igl.AABB()
    tree.init(v,f)
    result=dict(run=root.name,summary_sha256=digest(root/'summary.json'),hangar_sha256=digest(building),
                p40=p40(root,json.loads((root/'run.json').read_text()),(tree,v,f)),
                d435f=d435(root,json.loads((root/'fusion.json').read_text())),
                time=datetime.now().astimezone().isoformat())
    with args.out.open('x') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    require(json.loads(args.out.read_text())==result)
    del result['p40']['nav_sha256']
    print(result)
