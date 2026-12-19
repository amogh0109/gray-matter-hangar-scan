"""Offline R08 fixed-seat and moving-relief witnesses. No actuation or run data.
python -m research.industrial.release08.check_wrist
"""
import mujoco as mj
import numpy as np
from rebuild import r08_mount as mount, r08_robot as rob
from rebuild.engine_scene import world_mesh
from rebuild.engine_contacts import cgal, igl


def check():
    m,d = rob.build(tool=mount.attach)
    mj.mj_forward(m,d)
    tool = d.body('r08_tool0')

    def frame(name):
        v,f = world_mesh(m,d,m.geom(name).id)
        return ((v-tool.xpos)@tool.xmat.reshape(3,3))*1000,f

    def segments(name):
        v,f = frame(name)
        b,g = frame('r08_oa111')
        pairs = cgal.intersect_other(v,f,b,g,detect_only=True,first_only=False)[0]
        out = []
        for i,j in pairs:
            hit,plane,x,y = igl.tri_tri_intersection_test_3d(*v[f[i]][:,None],*b[g[j]][:,None])
            if not hit or plane:
                raise ValueError('Ambiguous or coplanar triangle pair')
            out.append([x.ravel(), y.ravel()])
        if not out:
            raise ValueError('Changed fixed contact evidence')
        return np.array(out)

    # Mesh evidence and nominal dimensions are separate. Never suppress contacts.
    for name in ('r08_col_wrist3','r08_vis_wrist3_vis0'):
        seg = segments(name)
        z = seg[:,:,2]
        p = seg[:,0,:2]
        r = seg[:,1,:2]-p
        rr = np.sum(r*r,axis=1)
        t = np.divide(-np.sum(p*r,axis=1),rr,out=np.zeros_like(rr),where=rr>0)
        radius = np.linalg.norm(p + np.clip(t,0,1)[:,None]*r,axis=1).min()
        print(name,len(seg),'segment min radius mm',radius,'z mm',z.min(),z.max())
        if z.min() < -4.001 or z.max() > .001 or radius < 31.26:
            raise ValueError('Wrist witness extends beyond observed seating zone')
    print('Nominal register axial margin mm',6.50-4.00,'nominal diameters mm',63,63)
    seg = segments('r08_mr130')
    p = seg.reshape(-1,3)
    q = p[abs(p[:,1]+65)>.01]
    holes = np.array([[25,50.5],[-25,50.5],[0,1.5]])
    radius = np.linalg.norm(q[:,None,[0,2]]-holes[None,:,:],axis=2).min(axis=1).max()
    print('camera',len(seg),'off-face endpoint max distance to screw axis mm',radius,
          'max depth mm',-65-p[:,1].min())
    if radius>2.71 or p[:,1].min() < -70 or p[:,1].max() > -64.99:
        raise ValueError('Changed adapter seat')

    # Isolated static postures beyond operational limits only for negative controls.
    links = ['r08_col_wrist1','r08_col_wrist2'] + ['r08_vis_wrist2_vis'+str(i) for i in range(3)]
    for deg in (-180,-150,-120,-100,-90,-89,0,89,90,100,120,150,180):
        d.joint(rob.JOINTS[-1]).qpos[0] = np.deg2rad(deg)
        mj.mj_forward(m,d)
        v,f = frame('r08_oa111')
        hits = []
        for name in links:
            b,g = frame(name)
            if len(cgal.intersect_other(v,f,b,g,detect_only=True,first_only=True)[0]):
                hits.append(name)
        print(deg,'MuJoCo contacts',d.ncon,'OA mesh hits',hits)
        if abs(deg)<=90 and (hits or d.ncon):
            raise ValueError('Contact inside roll screen')
        if abs(deg)>=120 and 'r08_col_wrist2' not in hits:
            raise ValueError('Lost wrist 2 negative control')


if __name__ == '__main__':
    check()
