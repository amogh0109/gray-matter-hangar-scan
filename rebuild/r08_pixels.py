"""Lossless measured pixel -> registered wrist PLY. No physics, planning or scoring."""
from bisect import bisect_right
from pathlib import Path
from types import SimpleNamespace
import hashlib
import io
import json
import numpy as np

MODE='mr130-indexed-v1'
IMAGE_BYTES=2448*2048*4
FRAME_BOUND=IMAGE_BYTES+65536
SECONDARY=Path('F:/GrayMatter-runs')
PRIMARY=Path('D:/GrayMatter-runs')
FLOOR=8<<30
CACHE_RESERVE=100_000_000


def paired(out):
    p=Path(out).resolve(strict=True)
    if p.name!='combined' or p.parent.parent!=PRIMARY:
        raise ValueError('Not a paired job')
    root=SECONDARY/p.parent.name
    if not root.is_dir() or root.resolve()!=root:
        raise ValueError('Missing or redirected paired folder')
    folder=root/'wrist-pixels'
    if folder.resolve()!=folder:
        raise ValueError('Redirected pixel folder')
    return folder


def ids_path(out,i,frame):
    name=f'{i:05d}.pixels.npy'
    if frame['pixels']!=name:
        raise ValueError('Unexpected pixel file')
    where=frame.get('pixel_volume','primary')
    if where=='paired':
        return paired(out)/name
    if where!='primary':
        raise ValueError('Unknown pixel volume')
    return Path(out)/'mr130'/name


def _array(path,sha):
    with path.open('rb') as f:
        if hashlib.file_digest(f,'sha256').hexdigest()!=sha:
            raise ValueError(f'Changed measured file {path.name}')
        f.seek(0)
        return np.load(f,allow_pickle=False)


def measured(out,i,frame):
    name=f'{i:05d}.z.npy'
    if frame['depth']!=name:
        raise ValueError('Unexpected depth filename')
    z=_array(Path(out)/'mr130'/name,frame['depth_sha256'])
    ids=_array(ids_path(out,i,frame),frame['pixels_sha256'])
    if (z.dtype!='<f4' or z.shape!=(2048,2448) or not np.isfinite(z).all()
            or ids.dtype!='<u4' or ids.shape!=(frame['points'],) or not (ids[1:]>ids[:-1]).all()
            or len(ids) and ids[-1]>=z.size):
        raise ValueError('Malformed exposure')
    return z,ids


def frame_bytes(out,i,x):
    from .r08_sensor import recover
    z,ids=measured(out,i,x)
    transform=np.array(x['estimated_world_T_camera'],dtype=float)
    payload=np.empty((len(ids),3),'<f4')
    for j in range(0,len(ids),150000):
        s=slice(j,j+150000)
        payload[s]=recover(ids[s],z,transform)
    if hashlib.sha256(payload).hexdigest()!=x['xyz_sha256']:
        raise ValueError('Measured pixels do not reproduce registered XYZ')
    return memoryview(payload.reshape(-1)).cast('B')


class Mobile:
    name='mobile.ply'
    suffix='.ply'
    def __init__(self,out,frames,n):
        from .r08_fixed import header
        self.out=Path(out)
        self.header=header(n)
        self.size=len(self.header)+12*n
        self.frames=frames
        self.starts=[]
        pos=0
        for i,x in enumerate(frames):
            record=self.out/'mr130'/f'{i:05d}.json'
            if (x['offset']!=pos or not 0<=x['points']<=2448*2048 or
                    json.loads(record.read_bytes())!=x):
                raise ValueError('Changed wrist frame or offset')
            self.starts.append(pos*12)
            pos+=x['points']
        if pos!=n:
            raise ValueError('Unaccounted mobile rows')

    def stat(self):
        return SimpleNamespace(st_size=self.size)

    def open(self,mode='rb'):
        if mode!='rb':
            raise ValueError('Read-only mobile measurements')
        return io.BufferedReader(PixelReader(self),buffer_size=262144)

    def digest(self):
        h=hashlib.sha256(self.header)
        for i,x in enumerate(self.frames):
            h.update(frame_bytes(self.out,i,x))
        return h.hexdigest()


class PixelReader(io.RawIOBase):
    def __init__(self,cloud):
        self.cloud=cloud
        self.pos=0
        self.last=-1

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self,offset,whence=0):
        target=[0,self.pos,self.cloud.size][whence]+offset
        if target<0:
            raise ValueError('Negative seek')
        self.pos=target
        return target

    def readinto(self,buf):
        c=self.cloud
        if self.pos>=c.size or not len(buf):
            return 0
        k=self.pos-len(c.header)
        if k<0:
            data=c.header[self.pos:self.pos+len(buf)]
        else:
            i=bisect_right(c.starts,k)-1
            if i!=self.last:
                self.payload=frame_bytes(c.out,i,c.frames[i])
                self.last=i
            start=k-c.starts[i]
            data=self.payload[start:start+len(buf)]
        if not len(data):
            raise OSError('Short exposure')
        buf[:len(data)]=data
        self.pos+=len(data)
        return len(data)


def mobile_path(out,fusion=None):
    out=Path(out)
    if fusion is None:
        fusion=json.loads((out/'fusion.json').read_bytes())
    path=out/'mobile.ply'
    if fusion.get('mobile_storage')==MODE:
        if path.exists() or (out/'mobile.ply.part').exists():
            raise ValueError('Ambiguous mobile output')
        return Mobile(out,fusion['frames'],fusion['mobile_points'])
    return path
