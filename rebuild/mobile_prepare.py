"""Offline, pinned vendor geometry preparation. Run from the project root."""
import hashlib
import json
from pathlib import Path
import struct
from urllib.request import urlopen
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor

import numpy as np

ROOT = Path(__file__).resolve().parent / 'mobile_assets'
BASE = "https://raw.githubusercontent.com/RobotnikAutomation/"
REPOS = {
    'robotnik_description': ('48b4d3cbe9c9db56cca7b6b1976890547c431d95', [
        'LICENSE', 'robots/rbkairos/rbkairos.urdf.xacro',
        'urdf/bases/rbkairos/rbkairos_base.urdf.xacro',
        'urdf/bodies/rbkairos/rbkairos_body.urdf.xacro',
        'urdf/wheels/mecanum_wheel/rbkairos_mecanum_wheel.urdf.xacro',
        'meshes/bases/rbkairos/rbkairos_chassis.stl',
        'meshes/bases/rbkairos/rbkairos_top_cover.stl',
        'meshes/wheels/mecanum_wheel/kairos_mecanum_wheel_1.dae',
        'meshes/wheels/mecanum_wheel/kairos_mecanum_wheel_2.dae']),
    'robotnik_sensors': ('0b86070f82b588cae5dd3abfe36fb6e478b7807e', [
        'LICENSE', 'robotnik_sensors/urdf/2d_lidar/sick_s300.urdf.xacro',
        'robotnik_sensors/urdf/depth/intel_realsense_d435.urdf.xacro',
        'robotnik_sensors/urdf/imu/vectornav.urdf.xacro',
        'robotnik_sensors/meshes/imu/vectornav_vn100.stl',
        'robotnik_sensors/meshes/depth/intel_realsense_d435/intel_d435.stl',
        'robotnik_sensors/meshes/2d_lidar/sick/s300.dae'])
}


def fetch(task):
    repo, rev, name = task
    dest = ROOT / (repo+'-LICENSE.txt' if name == 'LICENSE' else Path(name).name)
    url = BASE + repo+'/'+rev+'/'+name
    if not dest.is_file():
        data = urlopen(url, timeout=35).read()
        if not data or data.startswith(b'<!') or data.startswith(b'version https'):
            raise ValueError(url)
        dest.write_bytes(data)
    return dict(url=url, filename=dest.name, sha256=hashlib.sha256(dest.read_bytes()).hexdigest())


def download():
    ROOT.mkdir(exist_ok=True)
    tasks = [(repo, rev, name) for repo, (rev, names) in REPOS.items() for name in names]
    with ThreadPoolExecutor(6) as pool:
        sources = list(pool.map(fetch, tasks))
    manifest = ROOT / 'sources.json'
    if manifest.exists() and json.loads(manifest.read_text()) != sources:
        raise ValueError("Source files differ from the pinned copy")
    manifest.write_text(json.dumps(sources, indent=2)+'\n')


def convert(file):
    """Bake flat Collada visual nodes, preserving triangles and both roller hands."""
    tree = ET.parse(file)
    for el in tree.iter():
        el.tag = el.tag.split("}")[-1]
    assert tree.find(".//up_axis").text == "Z_UP"
    assert float(tree.find(".//unit").get("meter")) == 1.
    triangles = []
    for node in tree.findall(".//visual_scene/node"):
        inst = node.find("instance_geometry")
        if inst is None:
            continue
        transform = np.fromstring(node.findtext("matrix"), sep=" ").reshape(4,4)
        mesh = tree.find(".//geometry[@id='%s']/mesh" % inst.get("url")[1:])
        src = mesh.find("vertices/input[@semantic='POSITION']").get("source")[1:]
        points = np.fromstring(mesh.findtext("source[@id='%s']/float_array" % src), sep=" ").reshape(-1,3)
        points = points @ transform[:3,:3].T + transform[:3,3]
        for block in mesh.findall("polylist") + mesh.findall("triangles"):
            if block.tag == "polylist":
                assert set(block.findtext("vcount").split()) == {"3"}
            step = max(int(i.get("offset")) for i in block.findall("input")) + 1
            offset = int(block.find("input[@semantic='VERTEX']").get("offset"))
            ids = np.fromstring(block.findtext("p"), dtype=int, sep=" ")[offset::step]
            assert ids.size == 3*int(block.get('count'))
            triangles.append(points[ids.reshape(-1,3)])
    faces = np.concatenate(triangles)
    n = np.cross(faces[:,1]-faces[:,0], faces[:,2]-faces[:,0])
    length = np.linalg.norm(n, axis=1)
    good = length > 1e-15
    records = np.zeros(good.sum(), dtype=[("n", "<3f"),("v","<9f"),("a","<u2")])
    records['v'] = faces[good].reshape(-1,9)
    records['n'] = n[good]/length[good,None]
    file.with_suffix('.stl').write_bytes(struct.pack("<80sI", b"Converted from Robotnik Collada", len(records))+records.tobytes())
    print(file.stem, faces.min((0,1)), faces.max((0,1)))


if __name__ == '__main__':
    download()
    for filename in ROOT.glob('*.dae'):
        convert(filename)

    # MuJoCo STL decoding accepts <=200k faces. Preserve every triangle.
    for name in ('rbkairos_chassis','intel_d435'):
        buf = (ROOT/(name+'.stl')).read_bytes()
        facets = np.frombuffer(buf, dtype=[("n","<3f"),("v","<9f"),("a","<u2")], offset=84)
        order = facets["v"][:,::3].mean(axis=1).argsort(kind='stable')
        for i, half in enumerate(np.array_split(order, 2)):
            out = struct.pack("<80sI",b"Robotnik mesh partition",len(half)) + facets[half].tobytes()
            (ROOT/(name+str(i)+'.stl')).write_bytes(out)
