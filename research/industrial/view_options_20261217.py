"""Release 07 optical diagnostics only. No acquisition, evaluator, or object input.
Run from the repository root with python -B -m research.industrial.view_options_20261217 RESULT
"""
import argparse
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from rebuild.engine_scene import Rays, HANGAR, stl_bytes, model_from_meshes, rig
from .check_p40_gst import model_for, inspect_seating

HERE = Path(__file__).resolve().parent


def measured_frame_check(result):
    """Count actual D435f sites in each on-axis window. No re-projection or point output."""
    f = read(result/'fusion.json')
    fx,fy,cx,cy = f['intrinsics_px']
    x = abs(np.arange(1280)-cx)/fx
    y = abs(np.arange(720)-cy)/fy
    windows = [('D435f',280,3000,2.,2.), ('MR130',800,2700,790/2600,650/2600),
               ('MR60',300,1100,570/1200,460/1200)]
    windows = [(k,low,high,(x<=hs)&(y[:,None]<=vs)) for k,low,high,hs,vs in windows]
    counts = []
    for i,frame in enumerate(f['frames']):
        name = f'depth/{i:05}.npy'
        assert frame['depth_file']==name
        buf=(result/name).read_bytes()
        assert sha256(buf).hexdigest()==frame['depth_sha256']
        z=np.load(BytesIO(buf),allow_pickle=False)
        assert z.dtype == np.uint16 and z.shape==(720,1280)
        assert np.count_nonzero(z)==frame['valid']
        counts.append([np.count_nonzero(mask & (z>=lo) & (z<=hi)) for _,lo,hi,mask in windows])
    print('D435f MR130 MR60: recorded D435f sites in angular/range gates, nonempty views')
    print(np.sum(counts,axis=0).tolist(),np.count_nonzero(counts,axis=0).tolist())
    # First repeat and relocation, evaluated against the same first registered exposure.
    frames = f['frames']
    pose=np.array([x['estimate'] for x in frames])
    pairs=[(i,k) for i,k in cKDTree(pose[:,:2]).query_pairs(.02)
           if abs(np.angle(np.exp(1j*(pose[i,2]-pose[k,2]))))<np.deg2rad(1)]
    print('Near repeat pairs, estimated XY <=20mm and yaw <1 degree:', pairs)
    with (result/'mobile.ply').open('rb') as stream:
        header=stream.read(1024).split(b'end_header\n')[0]
        assert b'format binary_little_endian 1.0' in header and header.count(b'property float')==3
        start=len(header)+len(b'end_header\n')
        for i,frame in enumerate(frames[:3]):
            stream.seek(start+12*frame['start'])
            cloud=np.fromfile(stream,dtype='<f4',count=frame['added']*3).reshape(-1,3)
            if not i:
                ref=cKDTree(cloud)
                continue
            delta=pose[i]-pose[0]
            dist=ref.query(cloud,workers=1)[0]
            print(i,'movement m/deg, retained rows, rows >50 mm from first:',
                  np.linalg.norm(delta[:2]),np.rad2deg(abs(delta[2])),len(dist),int(sum(dist>.05)))


def read(path):
    return json.loads(path.read_bytes())


def feasibility(result):
    # Inventory and proposed sites are for empty-hangar physics only.
    inventory = read(HERE/'release07'/'sensors.json')
    pc, camera = inventory['sensors'][:2]
    step = 2*np.pi / pc['physical_grid'][0]
    stations = read(HERE/'trial-p40-gst.json')['stations']
    planner = read(result/'planner'/'run.json')['stations']
    ids = np.array([s['id'] for s in planner], dtype=np.int64)
    assert ids.tolist() == pc['ids']
    with np.load(result/'mobile_map.npz', allow_pickle=False) as data:
        assert data['pitch_m'] == .5
        # Aggregate bins only. These are never samples or cloud output.
        centers = (data['cells']+.5)*data['pitch_m']-[40,36,0]
        masks, views = data['sources'], data['views']
        assert data['counts'].sum() == sum(s['points'] for s in planner)
    support = (masks[:,None] & (1 << (ids-1))) != 0
    assert np.array_equal(support.sum(axis=1),views)
    origins = np.array([s['xyz'] for s in planner])
    offset = origins[None,:,:]-centers[:,None,:]
    lengths = np.linalg.norm(offset,axis=2)
    old_dirs = offset/lengths[:,:,None]
    weak = views <= 2
    print('fixed cells, <=2 observations by distinct heads, median support',
          len(views),sum(weak),np.median(views))
    print('single removal (id, unsupported, drop below 2, measured returns)')
    print([(int(i),int(sum(v & (views==1))),int(sum(v & (views==2))),s['points'])
           for i,v,s in zip(ids,support.T,planner)])
    def loss(removed):
        left = support[:,~np.isin(ids,removed)].sum(axis=1)
        return int(sum(left==0)),int(sum((views>=2)&(left<2)))
    print('loss on removing S01/S03',loss([1,3]))
    # Candidate optical origins avoid substituting true poses in measured calculations.
    # Housing and feet use the existing physics-only assembly and setup tolerances.
    test = {'upper ends':{1:[39.25,0,13.65],3:[-39.25,0,13.65]},
            'middle ends':{1:[39.25,0,7.65],3:[-39.25,0,7.65]},
            'four at middle':{s['id']:s['xyz'] for s in
                read(HERE/'trial-p40-gst-multi.json')['stations'] if s['id'] in (5,7,16,17)}}
    if (loss([2])[0],loss([4])[0]) == (0,0):
        test['side pair to middle ends']={2:[39.25,0,7.65],4:[-39.25,0,7.65]}
        test['combined six']=test['four at middle'] | test['side pair to middle ends']
    hangar = Rays(model_from_meshes({'hangar':stl_bytes(HANGAR)}))
    print('fixed cases (seats, collisions, all bins with structural LOS, weak bins with LOS, '
          'weak + new angle >=30deg, preceding + <=3mm transverse pitch, existing support loss)')
    for name,swap in test.items():
        moved = [dict(s,xyz=swap.get(s['id'],s['xyz'])) for s in stations]
        check = inspect_seating(model_for(rig(moved,42017)))
        flags = np.zeros((4,len(views)),dtype=bool)
        for eye in swap.values():
            v = centers-eye
            distance = np.linalg.norm(v,axis=1)
            u = v/distance[:,None]
            d = hangar.trace(np.array(eye),u)
            los = ((d<0)|(d>distance)) & (u[:,2]>=np.sin(np.deg2rad(-55))) & (distance>=.4)&(distance<=120)
            cos = np.einsum('ijk,ik->ij',old_dirs,-u)
            novel = weak & los & (np.where(support,cos,-1).max(1)<=np.cos(np.deg2rad(30)))
            flags |= np.stack([los,weak&los,novel,novel&(distance*step<=.003)])
        print(name,len(check['planned_seating']),len(check['collisions']),flags.sum(1).tolist(),loss(list(swap)))
        assert check['verified']
    # Only estimated poses and measured fixed cells. Common origin for optics sensitivity.
    # No implied mount or feasible kinematics. No motion or scene generation.
    fusion = read(result/'fusion.json')
    assert fusion['mount_floor_m'] == camera['optical']['assumed_mount_floor_m']
    zmin,zmax=camera['range_m']
    dh,dv=np.tan(np.deg2rad(np.array(camera['fov_deg'])/2))
    print('mobile, recorded pose count', len(fusion['frames']))
    print('unique measured bins inside nominal frustum for pitch 0, union with +15/+30, '
          'optimistic any aim within max corner radius, corresponding weak counts')
    for model,near,far,hs,vs in [('D435f',zmin,zmax,dh,dv),
            ('MR130',.8,2.7,.790/2/1.30,.650/2/1.30),
            ('MR60',.3,1.1,.570/2/.60,.460/2/.60)]:
        flags=np.zeros((3,len(views)),bool)
        for frame in fusion['frames']:
            x,y,yaw=frame['estimate']
            c,s=np.cos(yaw),np.sin(yaw)
            local=(centers-[x,y,0]) @ np.array([[c,-s,0],[s,c,0],[0,0,1.]])-fusion['mount_floor_m']
            r=np.linalg.norm(local,axis=1)
            flags[2]|=(r>=near)&(r<=far*np.sqrt(1+hs**2+vs**2))
            for tilt in [0,15,30]:
                a=np.deg2rad(tilt)
                z=local[:,0]*np.cos(a)+local[:,2]*np.sin(a)
                h=local[:,2]*np.cos(a)-local[:,0]*np.sin(a)
                gate=(z>=near)&(z<=far)&(abs(local[:,1])<=hs*z)&(abs(h)<=vs*z)
                if tilt==0:
                    flags[0]|=gate
                flags[1]|=gate
        print(model,flags.sum(axis=1).tolist(),flags[:,weak].sum(axis=1).tolist())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('result',type=Path)
    parser.add_argument('--frames-only',action='store_true')
    args=parser.parse_args()
    (measured_frame_check if args.frames_only else feasibility)(args.result)
