"""Lossless native depth and pixel-ID storage and registered wrist PLY replay."""
from bisect import bisect_right
from pathlib import Path
from io import BytesIO, BufferedReader, RawIOBase
import hashlib
import json
import zlib
from types import SimpleNamespace

import numpy as np

MODE = 'r09-zlib-npy-v1'


def write_array(path, array):
    """Write exactly the logical NPY bytes compressed, with no raw duplicate."""
    path = Path(path)
    target = path.with_name(path.name+'.zlib')
    if path.exists() or target.exists():
        raise FileExistsError(path)
    raw = BytesIO()
    np.save(raw,array,allow_pickle=False)
    data = raw.getbuffer()
    with target.open('xb') as out:
        out.write(zlib.compress(data,1))
    return hashlib.sha256(data).hexdigest()


def read_array(path, expected_sha):
    path = Path(path)
    target = path.with_name(path.name+'.zlib')
    if path.exists() and target.exists():
        raise ValueError('Ambiguous storage')
    if target.exists():
        # Maximum supported native depth or ID NPY file, including header.
        maximum = 2448*2048*4+65536
        if target.stat().st_size>maximum+65536:
            raise ValueError('Oversized native array')
        decoder=zlib.decompressobj()
        raw=decoder.decompress(target.read_bytes(),maximum+1)
        if len(raw)>maximum or not decoder.eof or decoder.unused_data or decoder.unconsumed_tail:
            raise ValueError('Incomplete or oversized compressed measured array')
    else:
        raw=path.read_bytes()
    if hashlib.sha256(raw).hexdigest()!=expected_sha:
        raise ValueError('Changed native measurement')
    return np.load(BytesIO(raw),allow_pickle=False)


def measured(out, i, frame):
    depth, pixels = f'{i:05d}.z.npy', f'{i:05d}.pixels.npy'
    if (frame['depth'],frame['pixels'])!=(depth,pixels):
        raise ValueError('Unexpected measurement path')
    root=Path(out)/'mr130'
    z=read_array(root/depth,frame['depth_sha256'])
    ids=read_array(root/pixels,frame['pixels_sha256'])
    if (z.dtype!='<f4' or z.shape!=(2048,2448) or not np.isfinite(z).all()
            or ids.dtype!='<u4' or ids.shape!=(frame['points'],) or not (ids[1:]>ids[:-1]).all()
            or len(ids) and ids[-1]>=z.size):
        raise ValueError('Invalid recorded frame')
    return z,ids


def frame_bytes(out,i,frame):
    from .r08_sensor import recover
    z,ids=measured(out,i,frame)
    T=np.array(frame['estimated_world_T_camera'])
    points=np.empty((len(ids),3),'<f4')
    for start in range(0,len(ids),150000):
        piece=slice(start,start+150000)
        points[piece]=recover(ids[piece],z,T)
    if hashlib.sha256(points).hexdigest()!=frame['xyz_sha256']:
        raise ValueError('Reprojection differs from original measured XYZ')
    return memoryview(points.reshape(-1)).cast('B')


class Mobile:
    name='mobile.ply'
    suffix='.ply'

    def __init__(self,out,frames,n):
        from .r08_fixed import header
        self.out=Path(out)
        self.frames=frames
        self.header=header(n)
        self.size=len(self.header)+12*n
        if (self.out/'mobile.ply').exists() or (self.out/'mobile.ply.part').exists():
            raise ValueError('Ambiguous wrist representation')
        self.starts=[]
        count=0
        for i,frame in enumerate(frames):
            saved=json.loads((self.out/'mr130'/f'{i:05d}.json').read_bytes())
            if frame!=saved or frame['offset']!=count or not 0<=frame['points']<=2448*2048:
                raise ValueError('Unsealed frame')
            self.starts.append(count*12)
            count+=frame['points']
        if count!=n:
            raise ValueError('Incomplete wrist rows')

    def digest(self):
        h=hashlib.sha256(self.header)
        for i,frame in enumerate(self.frames):
            h.update(frame_bytes(self.out,i,frame))
        return h.hexdigest()

    def stat(self):
        return SimpleNamespace(st_size=self.size)

    def open(self,mode='rb'):
        if mode!='rb':
            raise ValueError('Read-only measured PLY')
        return BufferedReader(Reader(self),buffer_size=262144)


class Reader(RawIOBase):
    def __init__(self,cloud):
        self.cloud=cloud
        self.position=0
        self.last=-1

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.position

    def seek(self,offset,whence=0):
        if whence not in (0,1,2):
            raise ValueError('Invalid seek origin')
        position=[0,self.position,self.cloud.size][whence]+offset
        if position<0:
            raise ValueError('Invalid negative position')
        self.position=position
        return position

    def readinto(self,buffer):
        c=self.cloud
        if self.position>=c.size or not len(buffer):
            return 0
        pos=self.position-len(c.header)
        if pos<0:
            data=c.header[self.position:self.position+len(buffer)]
        else:
            i=bisect_right(c.starts,pos)-1
            if self.last!=i:
                self.payload=frame_bytes(c.out,i,c.frames[i])
                self.last=i
            start=pos-c.starts[i]
            data=self.payload[start:start+len(buffer)]
        if not len(data):
            raise ValueError('Unexpected empty frame')
        buffer[:len(data)]=data
        self.position+=len(data)
        return len(data)
