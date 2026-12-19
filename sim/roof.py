"""Generate an independent overhead or floor-center scan in the fixed frame."""
import argparse
import json
import numpy as np
from fixed import MODELS, OUT, SEED, COLS, ROWS, Scene, load_stl, register, scan
from refine import WIDTH, HEIGHT, TILE, occupied, fine_scan

DEST = OUT.parent/'roof'
CENTER = np.array([0., 0., 30.])
# Inverted, with the unobserved cone pointing up toward the mount.
FLIP = np.diag([1., -1., -1.]).astype('f')

class InvertedScene(Scene):
    def distance(self, origins, directions):
        return super().distance(origins, directions @ FLIP.T)

def main(bottom=False):
    station_id = 10 if bottom else 9
    origin = np.array([0.,0.,1.178]) if bottom else CENTER
    orientation = np.eye(3,dtype='f') if bottom else FLIP
    folder = OUT.parent/'bottom' if bottom else DEST
    filename = f'{station_id}.bin'
    h = load_stl(MODELS/'Hangar_model.stl')
    hangar = Scene(h)
    scene = (Scene if bottom else InvertedScene)(h,load_stl(MODELS/'b787_10.stl'))
    for dense in [False, True]:
        rng = np.random.default_rng(SEED+station_id)
        center = (origin+rng.normal(0,.001,3)).astype('f')
        rx,ry,rz = rng.normal(0,np.deg2rad(5/3600),3)
        k = np.array([[0,-rz,ry],[rz,0,-rx],[-ry,rx,0]])
        rot = (np.eye(3)+k+.5*k@k).astype('f') @ orientation
        bias = rng.uniform(-.001,.001)
        station = dict(id=station_id,xyz=origin.tolist(),inverted=not bottom)
        if dense:
            dest = folder/'refined'
            tiles = occupied(folder/filename,center,rot)
            station.update(tiles=len(tiles),tile=TILE)
            returns = fine_scan(scene,origin,bias,rng,tiles)
            cols,rows = WIDTH,HEIGHT
        else:
            dest = folder
            returns = scan(scene,origin,bias,rng)
            cols,rows = COLS,ROWS
        dest.mkdir(exist_ok=True,parents=True)
        src = dest/filename
        with src.open('wb') as f:
            register(returns,center,rot,hangar,f)
        station['points'] = src.stat().st_size//12
        (dest/'station.json').write_text(json.dumps(dict(station=station,cols=cols,rows=rows,seed=SEED)))
        print(station,flush=True)

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--bottom',action='store_true')
    main(parser.parse_args().bottom)
