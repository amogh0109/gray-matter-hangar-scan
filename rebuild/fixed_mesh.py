"""Local, in-memory conversion of the user-supplied Focus Premium GLB.

The tripod, ground and labels are outside the qualified instrument geometry.
Never distribute the source or conversions before licensing review.
"""
from functools import lru_cache
from hashlib import sha256
import json
from pathlib import Path
import struct

import numpy as np
from scipy.spatial.transform import Rotation

SOURCE = Path(__file__).resolve().parents[1] / 'public/fixed/faro.glb'
SHA = 'ee419bf2ddacb142c660102778eccb2b57cd9c14f9c192e0840336df1b1b6f43'


def _extract():
    raw = SOURCE.read_bytes()
    if sha256(raw).hexdigest() != SHA:
        raise ValueError('Unexpected Focus Premium asset. Check its frames and license.')
    n = struct.unpack_from('<I', raw, 12)[0]
    gltf = json.loads(raw[20:20+n])
    binary = memoryview(raw)[28+n:]

    def read(index):
        a = gltf['accessors'][index]
        v = gltf['bufferViews'][a['bufferView']]
        dtype = {5123:'<u2',5125:'<u4',5126:'<f4'}[a['componentType']]
        shape = (a['count'],) + ((3,) if a['type']=='VEC3' else ())
        return np.ndarray(shape, dtype, binary, v.get('byteOffset',0)+a.get('byteOffset',0))

    def walk(idx, frame):
        node = gltf['nodes'][idx]
        m = np.eye(4)
        if 'matrix' in node:
            m = np.array(node['matrix']).reshape(4,4).T
        else:
            m[:3,:3] = Rotation.from_quat(node.get('rotation',[0,0,0,1])).as_matrix() * node.get('scale',[1,1,1])
            m[:3,3] = node.get('translation',[0,0,0])
        m = frame @ m
        if 'mesh' in node:
            for p in gltf['meshes'][node['mesh']]['primitives']:
                xyz = read(p['attributes']['POSITION']) @ m[:3,:3].T + m[:3,3]
                faces = read(p['indices']).reshape(-1,3)
                yield idx, p.get('material'), xyz[faces]
        for child in node.get('children',[]):
            if child in (2, 3, 6, 3339, 3350, 3357):
                continue
            yield from walk(child, m)
    frame = np.eye(4)
    frame[:3,:3] = Rotation.from_euler('x',90,degrees=True).as_matrix()
    yield from walk(0, frame)

# Material RGB and GLB node IDs. No Gitzo mounting hardware or billboard text.
_PARTS = {
    'shell': ((67,73,80), (3336,)),
    'trim': ((155,167,174), (3338,3322)),
    'mirror': ((91,151,178), (3326,3327)),
    'base': ((42,47,56), (3324,)),
    'controls': ((52,168,107), (3329,3330)),
    'screen': ((18,27,37), (3337,)),
}


@lru_cache(maxsize=1)
def head_meshes():
    """Tuple of (part, RGB bytes, triangle array [N,3,3] in metres), local +Z up."""
    nodes = {i:t for i, _, t in _extract()}
    raw = {name:np.concatenate([nodes[i] for i in ids]) for name, (_,ids) in _PARTS.items()}
    size = np.ptp(np.concatenate(list(raw.values())),axis=(0,1))
    # The source mirror axis is already at (0,0,0). Fit dimensions about this datum.
    scale = np.array([.230,.103,.183])/size
    if not np.all(abs(scale - 1) < .04):
        raise ValueError('Unexpected scanner dimensions')
    parts = []
    for k,t in raw.items():
        t = (t*scale).astype('<f4')
        normals = np.cross(t[:,1]-t[:,0], t[:,2]-t[:,0])
        t = t[np.linalg.norm(normals,axis=-1)>1e-12]
        t.flags.writeable = False
        parts.append((k,_PARTS[k][0],t))
    return tuple(parts)


def binary_stl(triangles):
    """MuJoCo reads these virtual files through MjModel.from_xml_string(assets=...)."""
    data = np.zeros(len(triangles),dtype=[('normal','<f4',3),('v','<f4',(3,3)),('attr','<u2')])
    data['v'] = triangles
    normals = np.cross(triangles[:,1]-triangles[:,0], triangles[:,2]-triangles[:,0])
    data['normal'] = normals/np.linalg.norm(normals,axis=1)[:,None]
    return struct.pack('<80sI',b'Focus Premium | local only',len(data))+data.tobytes()
