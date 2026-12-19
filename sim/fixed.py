"""Development scan, separate from the mobile replay. See FIXED.md."""
from pathlib import Path
import argparse, json, time
import numpy as np
from simulator import Scene, load_stl

ROOT = Path(__file__).resolve().parents[1]
MODELS = ROOT / "public/models"
OUT = ROOT / "analysis/.staging/fixed"
SEED = 787
# Optical centres at the model mirror. Tripod ground plane 1.178 m below it.
LOW = [(39.2, 0), (0, -35.2), (-39.2, 0), (0, 35.2)]
HIGH = [(39.2,-22), (-39.2,-22), (-39.2,22), (39.2,22)]
STATIONS = [(x,y,1.178) for x,y in LOW] + [(x,y,13.178) for x,y in HIGH]
COLS = 40960 // 4
STEP = 2*np.pi/COLS
ROWS = round(COLS*150/360)
ELEV = ((np.arange(ROWS)+.5)*STEP-np.pi/3).astype('f')
SIGMA = np.deg2rad(19/3600)

def layout(raised):
    return [(x,y,z+1 if raised and i>=4 else z) for i,(x,y,z) in enumerate(STATIONS)]

def reuse_floor(folder, stations, cols):
    original = json.loads((folder/'stations.json').read_text())
    assert original['seed']==SEED and original['cols']==cols
    floor = original['stations'][:4]
    for i,s in enumerate(floor,1):
        assert s['id']==i and tuple(s['xyz'])==stations[i-1]
        assert (folder/f'{i}.bin').stat().st_size==12*s['points']
    return floor

def scan(scene, pos, bias, rng):
    """First returns only. No object IDs or true poses exported to registration."""
    for start in range(0, COLS, 64):
        az = np.arange(start, start+64, dtype='f')[:,None]*STEP
        el = ELEV[None,:]
        # Beam direction uncertainty is separate from the common survey error.
        a = az + rng.standard_normal((64,ROWS),dtype='f')*np.float32(SIGMA)
        e = el + rng.standard_normal((64,ROWS),dtype='f')*np.float32(SIGMA)
        dirs = np.stack([np.cos(a)*np.cos(e),np.sin(a)*np.cos(e),np.sin(e)],axis=-1).reshape(-1,3)
        origins = np.repeat(pos[None].astype('f'),len(dirs),axis=0)
        d = scene.distance(origins,dirs)
        # Conservative dark-grey range noise, extended linearly beyond 25 m.
        d += bias + rng.standard_normal(d.shape,dtype='f')*(.0003 + np.maximum(d-10,0)*(.0001/15))
        valid = (d>=.5)&(d<=150)&(rng.random(len(d),dtype='f')>.02)
        j = np.flatnonzero(valid)
        alpha = az[j//ROWS,0]
        beta = ELEV[j%ROWS]
        nominal = np.stack([np.cos(alpha)*np.cos(beta),np.sin(alpha)*np.cos(beta),np.sin(beta)],axis=-1)
        yield nominal,d[j]

def register(measurements, center, rot, hangar, stream):
    for rays, depth in measurements:
        rays = (rays @ rot.T).astype('f')
        pts = center + rays*depth[:,None]
        x,y,z = pts.T
        # Suppress the known building envelope, then compare to mapped first hit.
        inside = (abs(x)<38.3)&(abs(y)<34.3)&(z>.04)&(z<23.9)
        pts, rays = pts[inside],rays[inside]
        expected = hangar.distance(np.repeat(center[None],len(rays),axis=0),rays)
        pts[depth[inside] < expected-.05].astype('<f4').tofile(stream)

def main(raised=False):
    dest = OUT.parent/'raised' if raised else OUT
    dest.mkdir(exist_ok=True, parents=True)
    h = load_stl(MODELS/'Hangar_model.stl')
    scene = Scene(h,load_stl(MODELS/'b787_10.stl'))
    hangar = Scene(h)
    started = time.perf_counter()
    stations = layout(raised)
    runs = reuse_floor(OUT,stations,COLS) if raised else []
    for i, xyz in enumerate(stations,1):
        if raised and i<=4: continue
        rng = np.random.default_rng(SEED+i)
        # Synthetic noisy survey, common per station. Axis-angle to rotation.
        pos = np.array(xyz)
        center = (pos+rng.normal(0,.001,3)).astype('f')
        rx,ry,rz = rng.normal(0,np.deg2rad(5/3600),3)
        k = np.array([[0,-rz,ry],[rz,0,-rx],[-ry,rx,0]])
        rot = (np.eye(3)+k+.5*k@k).astype('f')
        path = dest/f'{i}.bin'
        with path.open('wb') as file:
            register(scan(scene,pos,rng.uniform(-.001,.001),rng),center,rot,hangar,file)
        runs.append(dict(id=i,xyz=xyz,points=path.stat().st_size//12))
        print(runs[-1], round(time.perf_counter()-started,1),'s',flush=True)
    (dest/'stations.json').write_text(json.dumps(dict(stations=runs,cols=COLS,rows=ROWS,seed=SEED)))

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--raised',action='store_true')
    main(parser.parse_args().raised)
