"""Single measured fixed + R09 wrist PLY, streamed from two immutable sources."""
import hashlib
import io
from pathlib import Path
from types import SimpleNamespace
from .merged_stream import header
from .r08_compact_bridge import Cloud
from .r08_capture import digest,save
from .r08_nav import read
from .r09_store import Mobile


class Combined:
    name='merged.ply'
    suffix='.ply'

    def __init__(self,fixed,out):
        self.fixed=Cloud(Path(fixed)/'combined',mobile=False)
        fusion=read(Path(out)/'fusion.json')
        self.mobile=Mobile(out,fusion['frames'],fusion['mobile_points'])
        if self.fixed.digest!=fusion['sha256']['scan.ply'] or self.fixed.count!=fusion['fixed_points']:
            raise ValueError('Changed fixed reference')
        self.header=header(fusion['merged_points'])
        self.fixed_bytes=self.fixed.size-len(self.fixed.header)
        self.size=len(self.header)+self.fixed_bytes+self.mobile.size-len(self.mobile.header)

    def stat(self):
        return SimpleNamespace(st_size=self.size)

    def open(self,mode='rb'):
        if mode!='rb':
            raise ValueError('Read-only measured output')
        return io.BufferedReader(Reader(self),buffer_size=262144)


class Reader(io.RawIOBase):
    def __init__(self,cloud):
        self.cloud=cloud
        self.pos=0
        self.fixed=cloud.fixed.open()
        self.mobile=cloud.mobile.open()

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self,offset,whence=0):
        if whence not in (0,1,2):
            raise ValueError('Invalid position')
        pos=[0,self.pos,self.cloud.size][whence]+offset
        if pos<0:
            raise ValueError('Negative seek')
        self.pos=pos
        return pos

    def close(self):
        self.fixed.close()
        self.mobile.close()
        super().close()

    def readinto(self,buffer):
        c=self.cloud
        if self.pos>=c.size or not len(buffer):
            return 0
        offset=self.pos-len(c.header)
        if offset<0:
            data=c.header[self.pos:self.pos+len(buffer)]
        elif offset<c.fixed_bytes:
            self.fixed.seek(len(c.fixed.header)+offset)
            data=self.fixed.read(min(len(buffer),c.fixed_bytes-offset))
        else:
            self.mobile.seek(len(c.mobile.header)+offset-c.fixed_bytes)
            data=self.mobile.read(len(buffer))
        if not len(data):
            raise ValueError('Unexpected combined stream length')
        buffer[:len(data)]=data
        self.pos+=len(data)
        return len(data)


def seal(fixed,out):
    """Verify complete logical standard export without storing a second PLY."""
    cloud=Combined(fixed,out)
    fusion=read(out/'fusion.json')
    if cloud.mobile.digest()!=fusion['sha256']['mobile.ply']:
        raise ValueError('Changed mobile evidence')
    h=hashlib.sha256()
    count=0
    with cloud.open() as f:
        while block:=f.read(2**20):
            h.update(block)
            count+=len(block)
    if count!=cloud.size:
        raise ValueError('Incomplete logical export')
    result=dict(merged_sha256=h.hexdigest(),merged_bytes=cloud.size,points=fusion['merged_points'],
                fusion_sha256=digest(out/'fusion.json'),motion_sha256=digest(out/'motion.json'),
                fixed_sha256=digest(fixed/'combined/run.json'))
    save(out/'summary.json',result)
    return result
