"""Seekable single PLY reconstructed from R10 sealed native fixed and wrist evidence."""
from bisect import bisect_right
import hashlib
import io
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from .merged_stream import header
from .r08_capture import digest,require,save
from .r10_evidence import read
from .r10_native_store import Records
from .r08_compact import _projection
from .r09_store import Mobile


class Cloud:
    name='merged.ply'
    suffix='.ply'
    def __init__(self,out,mobile=True):
        self.out=Path(out)
        fixed=self.out/'fixed'
        motion=self.out/'motion'
        self.manifest=read(fixed/'run.json')
        index=read(fixed/'fixed-index.json')
        fusion=read(motion/'fusion.json')
        request=read(motion/'request.json')
        require(request['fixed_sha256']==index['manifest_sha256']==digest(fixed/'run.json')
                and request['fixed_index_sha256']==digest(fixed/'fixed-index.json')
                and fusion['sha256']['scan.ply']==index['sha256']
                and index['points']==self.manifest['points']==fusion['fixed_points'],
                'Changed measured fixed index')
        self.fixed_n=index['points']
        self.mobile=Mobile(motion,fusion['frames'],fusion['mobile_points']) if mobile else None
        self.header=header(fusion['merged_points'] if mobile else self.fixed_n)
        self.size=len(self.header)+12*self.fixed_n+(self.mobile.size-len(self.mobile.header) if mobile else 0)
        self.blocks=index['blocks']
        self.starts=[]
        self.span_starts=[s['offset'] for s in self.manifest['spans']]
        pos=0
        for start,n,h in self.blocks:
            require(start==pos and 0<n<=2_000_000 and len(h)==64,'Invalid fixed block offsets')
            self.starts.append(start)
            pos+=n
        require(pos==self.fixed_n,'Missing fixed native bytes')
        if not mobile:
            self.name='scan.ply'

    def stat(self):
        return SimpleNamespace(st_size=self.size)

    def open(self,mode='rb'):
        if mode!='rb':
            raise ValueError('Read-only measured cloud')
        return io.BufferedReader(Reader(self),buffer_size=262144)


class Reader(io.RawIOBase):
    def __init__(self,cloud):
        self.cloud=cloud
        self.pos=0
        self.previous=-1
        self.mobile=cloud.mobile.open() if cloud.mobile else None
        self.span=-1
        self.records=None

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self,offset,whence=0):
        if whence not in (0,1,2):
            raise ValueError('Invalid seek')
        pos=[0,self.pos,self.cloud.size][whence]+offset
        if pos<0:
            raise ValueError('Negative seek')
        self.pos=pos
        return pos

    def close(self):
        if self.mobile is not None:
            self.mobile.close()
        if self.records is not None:
            self.records.__exit__(None,None,None)
            self.records=None
        super().close()

    def readinto(self,buf):
        c=self.cloud
        if self.pos>=c.size or not len(buf):
            return 0
        offset=self.pos-len(c.header)
        if offset<0:
            data=c.header[self.pos:self.pos+len(buf)]
        elif offset<12*c.fixed_n:
            j=bisect_right(c.starts,offset//12)-1
            start,n,expected=c.blocks[j]
            if self.previous!=j:
                i=bisect_right(c.span_starts,start)-1
                span=c.manifest['spans'][i]
                span_offset=start-span['offset']
                require(0<=span_offset<=span['points']-n,'Fixed block crosses native span boundary')
                if self.span!=i:
                    if self.records is not None:
                        self.records.__exit__(None,None,None)
                    self.records=Records(span)
                    self.emit=_projection(Path(span.get('calibration_stage',span['stage'])),span)
                    self.span=i
                values=self.emit(self.records.slice(span_offset,span_offset+n))
                data=values.tobytes()
                require(hashlib.sha256(data).hexdigest()==expected,'Changed logical fixed block')
                self.payload=data
                self.previous=j
            delta=offset-start*12
            data=self.payload[delta:delta+len(buf)]
        else:
            self.mobile.seek(len(c.mobile.header)+offset-12*c.fixed_n)
            data=self.mobile.read(len(buf))
        if not len(data):
            raise OSError('Unexpected logical cloud end')
        buf[:len(data)]=data
        self.pos+=len(data)
        return len(data)


def seal(out):
    out=Path(out)
    cloud=Cloud(out)
    fusion=read(out/'motion/fusion.json')
    require(cloud.mobile.digest()==fusion['sha256']['mobile.ply'],'Changed mobile measurement')
    sha=hashlib.sha256()
    size=0
    with cloud.open() as f:
        while data:=f.read(2**20):
            sha.update(data)
            size+=len(data)
    require(size==cloud.size,'Incomplete merged stream')
    result=dict(merged_bytes=size,merged_sha256=sha.hexdigest(),points=fusion['merged_points'],
                fixed_sha256=digest(out/'fixed/run.json'),fusion_sha256=digest(out/'motion/fusion.json'),
                motion_sha256=digest(out/'motion/motion.json'))
    if cloud.manifest.get('hardware_profile')=='r11-geb271-v1':
        ledger=cloud.manifest['power_ledger']
        result.update(hardware_profile=cloud.manifest['hardware_profile'],physical_dispatch=False,
            layout_variant=cloud.manifest['layout_variant'],physical_layout_sha256=cloud.manifest['physical_layout_sha256'],
            fixed_power_scenario=ledger['profile']['scenario'],fixed_powered_time_s=ledger['elapsed_s'],
            fixed_energy_scenarios=ledger['energy_scenarios'])
        result['mobile_energy_sha256']=digest(out/'motion/mobile-energy.json')
    save(out/'summary.json',result)
    return result
