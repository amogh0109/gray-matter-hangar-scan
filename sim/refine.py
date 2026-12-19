"""Re-scan angular tiles indicated by quarter-resolution measurements, at native pitch."""
import argparse
import json
import time
import numpy as np
from fixed import MODELS, OUT, SEED, SIGMA, Scene, load_stl, register, layout, reuse_floor

DEST = OUT.parent/'refined'
WIDTH = 40960
STEP = 2*np.pi/WIDTH
HEIGHT = round(WIDTH*150/360)
TILE = 32

def occupied(path, center, rot):
    # Convert registered coarse measurements back into the estimated scanner frame.
    p = (np.fromfile(path,'<f4').reshape(-1,3) - center) @ rot
    a = np.arctan2(p[:,1],p[:,0]).astype(float)
    e = np.arctan2(p[:,2],np.hypot(p[:,0],p[:,1])).astype(float)
    x = np.rint(a/STEP).astype(int) % WIDTH
    y = np.floor((e+np.pi/3)/STEP).astype(int).clip(0,HEIGHT-1)
    grid = np.zeros((WIDTH//TILE,(HEIGHT+TILE-1)//TILE),bool)
    grid[x//TILE,y//TILE] = True
    return np.argwhere(grid)

def directions(az, el):
    return np.stack([np.cos(az)*np.cos(el),np.sin(az)*np.cos(el),np.sin(el)],axis=-1)

def fine_scan(scene,pos,bias,rng,tiles):
    dx,dy = np.indices((TILE,TILE)).reshape(2,-1)
    for start in range(0,len(tiles),256):
        block = tiles[start:start+256]*TILE
        ix = (block[:,0,None]+dx).ravel()
        iy = (block[:,1,None]+dy).ravel()
        good = iy<HEIGHT
        az = (ix[good]*STEP).astype('f')
        el = ((iy[good]+.5)*STEP-np.pi/3).astype('f')
        a = az+rng.standard_normal(len(az),dtype='f')*np.float32(SIGMA)
        e = el+rng.standard_normal(len(el),dtype='f')*np.float32(SIGMA)
        rays = directions(a,e)
        d = scene.distance(np.repeat(pos[None].astype('f'),len(a),axis=0),rays)
        d += bias + rng.standard_normal(d.shape,dtype='f')*(.0003+np.maximum(d-10,0)*(.0001/15))
        valid = (d>=.5)&(d<=150)&(rng.random(len(d),dtype='f')>.02)
        yield directions(az[valid],el[valid]), d[valid]

def main(raised=False):
    source = OUT.parent/'raised' if raised else OUT
    dest = source/'refined' if raised else DEST
    dest.mkdir(exist_ok=True,parents=True)
    h = load_stl(MODELS/'Hangar_model.stl')
    scene = Scene(h,load_stl(MODELS/'b787_10.stl'))
    hangar = Scene(h)
    started = time.perf_counter()
    stations = layout(raised)
    runs = reuse_floor(DEST,stations,WIDTH) if raised else []
    for i in [3,1,2,4,5,6,7,8]:
        if raised and i<=4: continue
        xyz = stations[i-1]
        rng = np.random.default_rng(SEED+i)
        pos = np.array(xyz)
        center = (pos+rng.normal(0,.001,3)).astype('f')
        rx,ry,rz = rng.normal(0,np.deg2rad(5/3600),3)
        k = np.array([[0,-rz,ry],[rz,0,-rx],[-ry,rx,0]])
        rot = (np.eye(3)+k+.5*k@k).astype('f')
        tiles = occupied(source/f'{i}.bin',center,rot)
        path = dest/f'{i}.bin'
        with path.open('wb') as f:
            register(fine_scan(scene,pos,rng.uniform(-.001,.001),rng,tiles),center,rot,hangar,f)
        runs.append(dict(id=i,xyz=xyz,points=path.stat().st_size//12,tiles=len(tiles)))
        print(runs[-1],round(time.perf_counter()-started,1),'s',flush=True)
    (dest/'stations.json').write_text(json.dumps(dict(stations=sorted(runs,key=lambda s:s['id']),
        cols=WIDTH,rows=HEIGHT,seed=SEED,tile=TILE)))

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--raised',action='store_true')
    main(parser.parse_args().raised)
