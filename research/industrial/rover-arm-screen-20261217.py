"""Isolated component screen. Run from the project root. See companion Markdown."""
import argparse
import concurrent.futures
import hashlib
import json
from pathlib import Path
from urllib.request import urlopen
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
import scipy
from scipy.spatial import cKDTree
from scipy.stats import qmc
import xacro

UR = 'https://raw.githubusercontent.com/UniversalRobots/Universal_Robots_ROS2_Description/d2d53bb3dd80ff343852c01464474fd2aee18453/'
RB = 'https://raw.githubusercontent.com/RobotnikAutomation/robotnik_description/48b4d3cbe9c9db56cca7b6b1976890547c431d95/'
ASSETS = Path("rebuild/mobile_assets")
FILES = ["urdf/ur.urdf.xacro", "urdf/ur_macro.xacro", "urdf/inc/ur_common.xacro"]
def vendor_files(arm):
    links = {'ur7e':'ur5e','ur12e':'ur10e'}[arm]
    files = FILES + [f"config/{arm}/" + n + ".yaml" for n in
          ("default_kinematics", "joint_limits", "physical_parameters", "visual_parameters")]
    return files + [f"meshes/{links}/collision/" + n + ".stl" for n in
          ("base", "shoulder", "upperarm", "forearm", "wrist1", "wrist2", "wrist3")]
PLUS = "robots/rbkairos/rbkairos_plus.urdf.xacro"
BODY = "urdf/bodies/rbkairos/rbkairos_body.urdf.xacro"
ARM = "urdf/arms/ur_macro.urdf.xacro"

def load_arm(scratch,arm):
    fileset = vendor_files(arm)
    # Cache source data outside project. Xacro package path resolution only.
    vendor = scratch / 'source'
    def obtain(f):
        dest = vendor / f
        dest.parent.mkdir(parents=True, exist_ok=True)
        if not dest.exists():
            raw = urlopen((UR if f in fileset else RB) + f, timeout=15).read()
            dest.write_bytes(raw)
        return f, hashlib.sha256(dest.read_bytes()).hexdigest()
    with concurrent.futures.ThreadPoolExecutor(3) as pool:
        hashes = dict(pool.map(obtain, fileset + [PLUS, BODY, ARM]))
    assert (vendor / BODY).read_text() == (ASSETS / Path(BODY).name).read_text()
    mount = ET.parse(vendor / PLUS).find('.//{*}arm_ur')
    assert mount.get("parent").endswith("top_cover")
    assert mount.find("origin").get("xyz") == mount.find("origin").get("rpy") == "0 0 0"
    top = ET.parse(vendor / BODY).find('.//joint[@name="${prefix}top_cover_joint"]/origin')
    assert top.get("rpy") == "0 0 0"
    radius = ET.parse(vendor / BODY).find('.//{*}property[@name="wheel_radius"]').get("value")
    assert float(radius)==.127
    z = float(top.get("xyz").split()[2]) + float(radius)
    for f in FILES[:3]:
        e = scratch / f
        e.parent.mkdir(parents=True, exist_ok=True)
        s = (vendor / f).read_text().replace("$(find ur_description)/urdf", scratch.as_posix() + "/urdf")
        e.write_text(s.replace("$(find ur_description)", vendor.as_posix()))
    tree = ET.fromstring(xacro.process_file(str(scratch / FILES[0]), mappings={"ur_type":arm,"name":arm}).toxml())
    # Do not render. Keep the UR package collision meshes, inertias and joint limits.
    for link in tree.findall("link"):
        for v in link.findall("visual"):
            link.remove(v)
    files = {}
    for node in tree.findall(".//mesh"):
        f = node.get('filename').split("package://ur_description/")[-1]
        assert f in fileset
        node.set("filename",Path(f).name)
        files[Path(f).name] = (vendor/f).read_bytes()
    root = tree.find('link[@name="world"]')
    for name, dz in (("rbkairos_chassis0", .127-z), ("rbkairos_chassis1", .127-z), ("rbkairos_top_cover", .0065)):
        # Robotnik's original chassis collision + lid visual as conservative mesh check.
        col = ET.SubElement(root, "collision")
        ET.SubElement(col, "origin", xyz="0 0 " + str(dz), rpy="0 0 0")
        fn = name + ".stl"
        ET.SubElement(ET.SubElement(col, "geometry"), "mesh", filename=fn)
        files[fn] = (ASSETS/fn).read_bytes()
    ex = ET.SubElement(tree, 'mujoco')
    ET.SubElement(ex,'compiler',fusestatic='false',discardvisual='true')
    model = mj.MjModel.from_xml_string(ET.tostring(tree, encoding='unicode'), assets=files)
    assert model.nq == 6 and model.ngeom == 10 and model.body("tool0").id > 0
    return model,z,hashes

def fk(model,power,z):
    q = qmc.Sobol(d=6, scramble=True,seed=42).random_base2(power)
    q = qmc.scale(q,*model.jnt_range.T)
    data = mj.MjData(model)
    pair = {model.body('base_link_inertia').id,model.body('shoulder_link').id}
    tool = data.body('tool0')
    ix,xyz,axis = [],[],[]
    adjacent = floor = 0
    bodies = model.geom_bodyid!=0
    xyz0,half = model.geom_aabb[bodies,:3], model.geom_aabb[bodies,3:]
    for i,joints in enumerate(q):
        data.qpos[:] = joints
        mj.mj_forward(model,data)
        contacts = [set(model.geom_bodyid[g]) for g in data.contact.geom]
        adjacent += pair in contacts
        if any(c != pair for c in contacts):
            continue
        up = data.geom_xmat[bodies,6:9]
        bottom = data.geom_xpos[bodies,2]+z+np.sum(up*xyz0-abs(up)*half,axis=1)
        if np.min(bottom)<0:
            floor += 1
            continue
        ix.append(i)
        xyz.append(tool.xpos.copy())
        axis.append(tool.xmat.reshape(3,3)[:,2].copy())
    assert len(ix)>0
    return np.array(ix), np.array(xyz),np.array(axis),adjacent,floor

# Compare centering requirements only, with no hypothetical optical transforms.
LIMITS = {'MR60':(.30,1.10),'MR60_opt':(.35,.90),
          'MR130':(.8,2.70),'MR130_opt_omni':(1.,1.40)}

def summary(x):
    return np.round(np.percentile(x,[0,25,50,75,100]),5).tolist()

def measure(root, fusion, points, z, fk_data, field, do_fk):
    poses = np.array([f[field] for f in fusion['frames']])
    frames = fusion['frames']
    width,height = fusion['resolution']
    fx,fy,cx,cy = fusion['intrinsics_px']
    camera = np.array(fusion['mount_floor_m'])
    deck = np.array([0.,0.,z])
    count = len(points)
    hit = {}
    def mark(name,ix):
        if name not in hit:
            hit[name] = np.zeros(count,bool)
        hit[name][ix] = True
    closest = np.full(count,np.inf)
    req_pitch = np.full(count,np.inf)
    tree = cKDTree(points)
    ix,xyz,axis,*_ = fk_data
    maxd = max(hi for lo,hi in LIMITS.values()) + np.linalg.norm(xyz,axis=1).max()
    # All D435f frustum corners are within this radius of the deck reference.
    radius = max(maxd, np.linalg.norm(camera-deck)+fusion['range_m'][1]*
                 np.linalg.norm([1.,width/(2*fx),height/(2*fy)]))
    for frame,(x,y,yaw) in zip(frames,poses):
        c,s = np.cos(yaw),np.sin(yaw)
        subset = np.array(tree.query_ball_point([x,y,z],radius),dtype=int)
        local = (points[subset]-[x,y,0.]) @ np.array([[c,-s,0],[s,c,0],[0,0,1]])
        delta = local - camera
        u,v = (np.array([cx,cy])-delta[:,1:]*[fx,fy]/np.maximum(delta[:,0:1],1e-9)).round().astype(np.int64).T
        inside = ((delta[:,0]>=fusion['range_m'][0])&(delta[:,0]<=fusion['range_m'][1])
                  &(u>=0)&(u<width)&(v>=0)&(v<height))
        mark('D435f_frustum',subset[inside])
        if do_fk:
            depth_path = root / frame['depth_file']
            assert depth_path.resolve().parent == (root/'depth').resolve()
            assert hashlib.sha256(depth_path.read_bytes()).hexdigest() == frame['depth_sha256']
            depth = np.load(depth_path,allow_pickle=False)
            assert depth.shape == (height,width) and depth.dtype == np.uint16
            measured = depth[v[inside],u[inside]] * .001
            mark('D435f_valid_z',subset[inside][measured>0])
            for tolerance in (.02,.05):
                match = (measured>0)&(np.abs(measured-delta[inside,0])<=tolerance)
                mark(f'D435f_z_residual_le_{tolerance}',subset[inside][match])
        target = local-deck
        dist = np.linalg.norm(target,axis=1)
        el = np.degrees(np.arctan2(target[:,2],np.linalg.norm(target[:,:2],axis=1)))
        closest[subset] = np.minimum(closest[subset],dist)
        for name,(lo,hi) in LIMITS.items():
            ok = (dist>=lo)&(dist<=hi)
            mark('deck_'+name,subset[ok])
            mark('deck_top_'+name,subset[ok&(el<=30)])
            if name=='MR130':
                req_pitch[subset[ok]]=np.minimum(req_pitch[subset[ok]],el[ok])
        if not do_fk:
            # Determine possible centering at <=5 degrees to tool0 by exact
            # dot product after enclosing each conical shell in a sphere.
            active = dist <= maxd
            local_tree = cKDTree(target[active])
            original = subset[active]
            cos5 = np.cos(np.deg2rad(5.))
            for name,(lo,hi) in LIMITS.items():
                mid = (lo+hi)/2
                r = np.sqrt((hi-mid)**2+2*hi*mid*(1-cos5))
                cand = cKDTree(xyz+axis*mid).sparse_distance_matrix(
                    local_tree,r+1e-9,output_type='coo_matrix')
                qi,ti = cand.row,cand.col
                span = local_tree.data[ti]-xyz[qi]
                length = np.linalg.norm(span,axis=1)
                axial = np.einsum('ij,ij->i',span,axis[qi])
                valid = (length>=lo)&(length<=hi)&(axial>=cos5*length)
                for power in (12,14):
                    mark(f'flange_{power}_{name}_5',original[ti[valid&(ix[qi]<2**power)]])
            continue
        for j,goal in zip(subset[dist<=maxd],target[dist<=maxd]):
            offset = goal - xyz
            length = np.linalg.norm(offset,axis=1)
            axial = np.einsum('ij,ij->i',offset,axis)
            for name,(lo,hi) in LIMITS.items():
                usable = (length>=lo)&(length<=hi)
                for ang in (5,15,180):
                    valid = usable & (axial >= np.cos(np.deg2rad(ang))*length)
                    for power in (12,14):
                        if (valid & (ix < 2**power)).any():
                            mark(f'flange_{power}_{name}_{ang}',j)
    out = dict(n=count,counts={k:int(v.sum()) for k,v in sorted(hit.items())})
    if do_fk:
        out['nearest_deck_m'] = summary(closest)
        out['lowest_pitch_to_center_in_MR130_range_deg'] = summary(req_pitch[np.isfinite(req_pitch)])
        out['min_shift_to_MR60_outer_radius_m'] = summary(np.maximum(0,closest-1.1))
        for name in ('MR60','MR130'):
            a = hit['deck_'+name]
            b = hit.get('flange_14_'+name+'_5',np.zeros(count,bool))
            out[name+'_deck_only_both_flange_only_neither'] = [int(u.sum()) for u in (a&~b,a&b,~a&b,~a&~b)]
    return out

def screen(root, scratch, arm):
    fusion = json.loads((root/'fusion.json').read_text())
    stops = json.loads((root/'proposal.json').read_text())['stops']
    aims = np.array([s['aim'] for s in stops])
    assert (len(aims),len(fusion['frames'])) == (52,67)
    with (root/'scan.ply').open('rb') as f:
        header = f.read(512).split(b'end_header\n')[0]+b'end_header\n'
        assert b'element vertex 698731121\n' in header
        for stop,aim in zip(stops,aims):
            f.seek(len(header)+12*stop['row'])
            assert np.array_equal(np.frombuffer(f.read(12),dtype='<f4'),aim)
    cloud = np.fromfile(root/'display.bin',dtype='<f4').reshape(-1,3)
    assert len(cloud)==349891
    model,z,hashes = load_arm(scratch,arm)
    data = fk(model,14,z)
    ids,xyz,axis,adjacent,floor = data
    shoulder = model.body('shoulder_link').pos[2]
    reach = {'ur7e':.85,'ur12e':1.30}[arm]
    out = dict(arm=arm,shoulder_m=float(shoulder),reach_m=reach,floor_aabb_excluded=floor,mujoco=mj.__version__, numpy=np.__version__, scipy=scipy.__version__,
               source_sha256=hashes, z_m=z,adjacent_pairs_observed_in=adjacent,
               q_range=model.jnt_range.tolist(),accepted=len(xyz),
               accepted_first_4096=int((ids<4096).sum()),flange_height_m=summary(xyz[:,2]+z),
               frames_fit=sum(f['registration']['used'] for f in fusion['frames']),
               max_flange_from_shoulder_m=float(np.linalg.norm(xyz-[0.,0.,shoulder],axis=1).max()))
    # Restrict FK for the primary screen. Use both shoulder and arm-base
    # origins rather than infer the reach datum from a sales illustration.
    mask = (np.linalg.norm(xyz,axis=1)<=reach)&(np.linalg.norm(xyz-[0,0,shoulder],axis=1)<=reach)
    # SW5.26 joint table takes precedence over the distribution YAML.
    elbow = model.joint("elbow_joint").id
    samples = qmc.scale(qmc.Sobol(d=6,scramble=True,seed=42).random_base2(14),*model.jnt_range.T)
    out["radius_pass_before_elbow"] = int(mask.sum())
    mask &= abs(samples[ids,elbow])<=np.deg2rad(160)
    out["applied_elbow_limit_deg"] = 160
    cap = (ids[mask],xyz[mask],axis[mask],adjacent)
    out['cap_accepted'] = int(mask.sum())
    out['cap_first_4096'] = int((ids[mask]<4096).sum())
    out['cap_height_m'] = summary(xyz[mask,2]+z)
    out['exploratory_urdf_without_catalogue_caps'] = measure(root,fusion,aims,z,data,'estimate',True)
    out['input_sha256'] = {name:hashlib.sha256((root/name).read_bytes()).hexdigest()
                           for name in ('display.bin','proposal.json','fusion.json')}
    for field in ('estimate','odometry'):
        out[field]=measure(root,fusion,aims,z,cap,field,True)
    # Cross-check spatial indexing versus exhaustive pairwise tests.
    direct = measure(root,fusion,aims,z,cap,'estimate',False)['counts']
    assert all(v==out['estimate']['counts'].get(k,0) for k,v in direct.items())
    out['measured_index']=measure(root,fusion,cloud,z,cap,'estimate',False)
    return out

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('result',type=Path)
    p.add_argument('scratch',type=Path)
    args=p.parse_args()
    assert not args.scratch.resolve().is_relative_to(args.result.resolve())
    output={arm:screen(args.result,args.scratch,arm) for arm in ("ur7e","ur12e")}
    print(json.dumps(output,indent=2))

