"""Build three independent, metre-scale test fixtures and scan each in isolation."""
import json
from itertools import product
import numpy as np
from fixed import MODELS, OUT, SEED, Scene, load_stl, register, scan, layout
from refine import WIDTH, HEIGHT, TILE, occupied, fine_scan
from roof import InvertedScene, CENTER, FLIP

DEST = MODELS.parent / 'challenges'
STAGE = OUT.parent / 'challenges'
ORIGIN = np.array([8., -7., 0.])

def panel(a,b,c,d):
    return [(a,b,c),(a,c,d)]

def spool():
    # Sweep the closed material section about a horizontal axis.
    axis = np.deg2rad(38)
    u = np.array([np.cos(axis),np.sin(axis),0.])
    v = np.array([-u[1],u[0],0.])
    w = np.array([0.,0.,1.])
    def ring(x,r):
        theta = np.arange(96)[:,None]*np.pi/48
        return x*u + .76*w + r*(np.cos(theta)*v+np.sin(theta)*w)
    section = [(-1.9,.21),(1.9,.21),(1.9,.76),(1.73,.76),(1.73,.51),
               (1.53,.51),(1.42,.41),(-1.42,.41),(-1.53,.51),(-1.73,.51),
               (-1.73,.76),(-1.9,.76)]
    rings = [ring(*pair) for pair in section]
    mesh = []
    for a,b in zip(rings,rings[1:]+rings[:1]):
        for j in range(len(a)):
            mesh.extend(panel(a[j-1],b[j-1],b[j],a[j]))
    return mesh, (rings[0][0]+rings[1][1])/2

def casting(xs,ys,zs,material):
    # A shared rectilinear grid avoids T-junctions and internal faces.
    axes = [np.array(t) for t in (xs,ys,zs)]
    mid = [(t[:-1]+t[1:])/2 for t in axes]
    cells = {p for p in product(*(range(len(a)) for a in mid))
             if material(*(a[i] for a,i in zip(mid,p)))}
    mesh = []
    unit = np.eye(3,dtype=int)
    def vertex(p):
        return [a[i] for a,i in zip(axes,p)]
    for p in sorted(cells):
        for k,n in enumerate(unit):
            for sign in [-1,1]:
                if tuple(p+sign*n) in cells: continue
                b = np.array(p)+(n if sign>0 else 0)
                u,v = unit[(k+sign)%3],unit[(k-sign)%3]
                mesh.extend(panel(*(vertex(q) for q in (b,b+u,b+u+v,b+v))))
    return mesh

def die():
    # Square deep-draw tooling with a thick base, reinforcing ribs and three wells.
    ends = [-1.5,-1.35,-1.11,-.69,-.45,-.21,.21,.45,.69,1.11,1.35,1.5]
    def solid(x,y,z):
        a,b = abs(x),abs(y)
        if z<.18: return b<.93
        if z>.44 and b<.21 and (a<.21 or .69<a<1.11): return False
        return a<1.35 and (b<.53 or (z>2.26 and b<.69) or (z<2 and .21<a<.45 and b<.79))
    return casting(ends,[-.93,-.79,-.69,-.53,-.21,.21,.53,.69,.79,.93],
                   [0,.18,.44,2,2.26,2.5],solid), [0,0,.44]

def manifold():
    # Front port feeds a horizontal blind gallery behind the right-hand wall.
    def solid(x,y,z):
        if z<.16 or z>1.85: return True
        if abs(x)>1.55 or abs(y)>1: return False
        if .63<z<1.38:
            if -1.15<x<-.49 and y<.57: return False
            if -.09<y<.57 and -1.15<x<1.21: return False
        return True
    return casting([-1.7,-1.55,-1.15,-.49,1.21,1.55,1.7],
                   [-1.12,-1,-.09,.57,1,1.12],[0,.16,.63,1.38,1.85,2.01],solid), [1.21,.24,1.]

def build(name, factory):
    folder = DEST/name
    folder.mkdir(parents=True,exist_ok=True)
    mesh,target = factory()
    tri = np.array(mesh)+ORIGIN
    n = np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
    assert np.all(np.linalg.norm(n,axis=1)>0)
    buf = np.zeros(len(tri),dtype='<3f4,(3,3)<f4,<u2')
    buf['f0'] = n/np.linalg.norm(n,axis=1)[:,None]
    buf['f1'] = tri
    with (folder/f'{name}.stl').open('wb') as f:
        f.write(f'{name} | metres | world Z up'.encode().ljust(80))
        f.write(len(tri).to_bytes(4,'little'))
        buf.tofile(f)
    (folder/'witness.json').write_text(json.dumps((ORIGIN+target).tolist()))

def simulate(name):
    h = load_stl(MODELS/'Hangar_model.stl')
    obj = load_stl(DEST/name/f'{name}.stl')
    hangar = Scene(h)
    normal, inverted = Scene(h,obj), InvertedScene(h,obj)
    dest = STAGE/name
    dest.mkdir(parents=True,exist_ok=True)
    stations = []
    for i,xyz in enumerate(layout(True)+[CENTER.tolist()],1):
        pos = np.array(xyz)
        scene = inverted if i==9 else normal
        for dense in (False,True):
            rng = np.random.default_rng(SEED+i)
            center = (pos+rng.normal(0,.001,3)).astype('f')
            rx,ry,rz = rng.normal(0,np.deg2rad(5/3600),3)
            k = np.array([[0,-rz,ry],[rz,0,-rx],[-ry,rx,0]])
            rot = (np.eye(3)+k+.5*k@k).astype('f')
            if i==9: rot = rot@FLIP
            bias = rng.uniform(-.001,.001)
            coarse = dest/f'{i}-coarse.bin'
            if dense:
                tiles = occupied(coarse,center,rot)
                returns = fine_scan(scene,pos,bias,rng,tiles)
                path = dest/f'{i}.bin'
            else:
                returns = scan(scene,pos,bias,rng)
                path = coarse
            with path.open('wb') as f:
                register(returns,center,rot,hangar,f)
        stations.append(dict(id=i,xyz=xyz,inverted=i==9,tiles=len(tiles),points=path.stat().st_size//12))
        print(name,i,len(tiles),stations[-1]['points'],flush=True)
    (dest/'stations.json').write_text(json.dumps(dict(stations=stations,seed=SEED,cols=WIDTH,rows=HEIGHT,tile=TILE)))

if __name__=='__main__':
    import sys
    factories = dict(spool=spool,die=die,manifold=manifold)
    for name in sys.argv[1:] or factories:
        build(name,factories[name])
        simulate(name)
