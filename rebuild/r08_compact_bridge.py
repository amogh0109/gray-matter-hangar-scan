"""Integrity-checked virtual measured PLY for compact R08 jobs, including range reads."""
from bisect import bisect_right
import hashlib
import io
import json
import os
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from . import r08_compact as compact
from .r08_capture import require, save, digest
from .merged_stream import header,inspect
from .r08_nav import read
from .r08_pixels import mobile_path,Mobile

INDEX='measured-stream.json'
CHUNK=500_000



def seal(out,fusion):
    """One checked pass. Persist only block digests and a pair of whole-file digests."""
    out=Path(out)
    report=compact.load(out)
    n=report['points']
    path=mobile_path(out,fusion)
    if isinstance(path,Mobile):
        mobile,offset=fusion['mobile_points'],len(path.header)
    else:
        with path.open('rb') as f:
            mobile,offset=inspect(f)
    require(fusion['fixed_points']==n and fusion['mobile_points']==mobile and
            fusion['merged_points']==n+mobile,'Point count')
    fixed=hashlib.sha256(header(n))
    merged=hashlib.sha256(header(n+mobile))
    blocks=[]
    cursor=0
    def append(block):
        nonlocal cursor
        if not len(block) or len(block)%12 or len(block)>12*CHUNK:
            raise ValueError('Bad XYZ span')
        blocks.append([cursor,len(block)//12,hashlib.sha256(block).hexdigest()])
        cursor+=len(block)//12
        merged.update(block)
    for pts in compact.iter_xyz(out,chunk=CHUNK):
        buf=pts.tobytes()
        fixed.update(buf)
        append(buf)
    require(cursor==n and fixed.hexdigest()==fusion['sha256']['scan.ply'],'Fixed reconstruction mismatch')
    with path.open('rb') as f:
        wrist=hashlib.sha256(f.read(offset))
        while b:=f.read(12*CHUNK):
            wrist.update(b)
            append(b)
    require(cursor==n+mobile and wrist.hexdigest()==fusion['sha256']['mobile.ply'],'Mobile digest')
    save(out/INDEX,dict(rows=[n,mobile],blocks=blocks,sha256=merged.hexdigest(),fixed=fixed.hexdigest()))
    summary=dict(compact=True,merged_index_sha256=digest(out/INDEX),merged_sha256=merged.hexdigest(),
          merged_bytes=len(header(cursor))+12*cursor,points=cursor,files={**fusion['sha256'],
          **{p:digest(out/p) for p in ('motion.json','fusion.json','run.json','mobile-physics-seating.json')}})
    save(out/'summary.json',summary)
    return summary


class Cloud:
    suffix='.ply'
    def __init__(self,out,mobile=True):
        out=self.out=Path(out)
        self.name='merged.ply' if mobile else 'scan.ply'
        s=read(out/'summary.json')
        self.index_digest=digest(out/INDEX)
        require(s['compact'] and self.index_digest==s['merged_index_sha256'] and
                s['files']['run.json']==digest(out/'run.json'),'Changed stream manifest')
        data=read(out/INDEX)
        self.rows=tuple(data['rows'])
        n,k=self.rows
        self.count=n+k if mobile else n
        self.header=header(self.count)
        self.size=len(self.header)+12*self.count
        self.digest=data['sha256'] if mobile else data['fixed']
        self.report=compact.load(out)
        require(data['fixed']==s['files']['scan.ply'] and data['sha256']==s['merged_sha256']
                and self.report['points']==n and n+k==s['points'] and n>0 and k>=0,'Stream count')
        self.spans=list(compact._spans(out,self.report))
        self.starts=[v['offset'] for _,v in self.spans]
        self.blocks=data['blocks']
        self.offsets=[]
        pos=0
        for i,length,h in self.blocks:
            require(i==pos and 0<length<=CHUNK and len(h)==64,'Bad stream block')
            self.offsets.append(i)
            pos+=length
        require(pos==n+k,'Missing blocks')

    def stat(self):
        return SimpleNamespace(st_size=self.size)

    def open(self,mode='rb'):
        if mode!='rb':
            raise ValueError('Read only')
        return io.BufferedReader(Reader(self),buffer_size=262144)


class Reader(io.RawIOBase):
    def __init__(self,cloud):
        self.cloud=cloud
        self.pos=0
        self.previous=self.station=-1
        self.mobile=None

    def close(self):
        if self.mobile is not None:
            self.mobile.close()
        super().close()

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self,offset,whence=0):
        pos=[0,self.pos,self.cloud.size][whence]+offset
        if pos<0:
            raise ValueError('Negative seek')
        self.pos=pos
        return pos

    def fetch(self,k):
        c=self.cloud
        row,n,h=c.blocks[k]
        if row<c.rows[0]:
            sid=bisect_right(c.starts,row)-1
            root,span=c.spans[sid]
            rel=row-span['offset']
            if not 0<=rel<=span['points']-n:
                raise OSError('Block crosses a station boundary')
            if self.station!=sid:
                self.emit=compact._projection(root,span)
                self.station=sid
            with compact.retained_path(root,span).open('rb') as f:
                f.seek(rel*8)
                data=self.emit(np.fromfile(f,dtype=compact.EVIDENCE,count=n)).tobytes()
        else:
            if self.mobile is None:
                path=mobile_path(c.out)
                self.mobile=path.open('rb')
                self.offset=len(path.header) if isinstance(path,Mobile) else inspect(self.mobile)[1]
            self.mobile.seek(self.offset+(row-c.rows[0])*12)
            data=self.mobile.read(12*n)
        if len(data)!=n*12 or hashlib.sha256(data).hexdigest()!=h:
            raise OSError('Changed measured payload')
        return data

    def readinto(self,buf):
        c=self.cloud
        size=min(len(buf),c.size-self.pos)
        if size<=0:
            return 0
        start=self.pos-len(c.header)
        if start<0:
            data=c.header[self.pos:self.pos+size]
        else:
            k=bisect_right(c.offsets,start//12)-1
            if self.previous!=k:
                self.data=self.fetch(k)
                self.previous=k
            delta=start-c.offsets[k]*12
            data=self.data[delta:delta+size]
        if not data:
            raise OSError('No data at requested offset')
        buf[:len(data)]=data
        self.pos+=len(data)
        return len(data)
