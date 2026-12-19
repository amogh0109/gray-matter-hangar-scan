"""Block-indexed, lossless P40 native range/index storage."""
from bisect import bisect_right
from pathlib import Path
import hashlib
import json
import zlib
import numpy as np
from .r08_capture import digest,save,require
from .r08_compact import EVIDENCE

MAX_ROWS=500000
MODE='r10-native-delta-xor-zlib-v1'


def encode(rows):
    raw=np.frombuffer(rows.tobytes(),dtype='<u4').reshape(-1,2).copy()
    if len(raw)>1:
        raw[1:,0]=raw[1:,0]-raw[:-1,0]
        raw[1:,1]=raw[1:,1]^raw[:-1,1]
    # Byte planes improve compression of close native angles and ranges.
    shuffled=np.ascontiguousarray(raw.view('u1').reshape(-1,8).T)
    return zlib.compress(shuffled,1)


def decode(data,n):
    require(0<n<=MAX_ROWS,'Invalid block length')
    decoder=zlib.decompressobj()
    raw=decoder.decompress(data,n*8+1)
    require(len(raw)==n*8 and decoder.eof and not decoder.unused_data and not decoder.unconsumed_tail,
            'Corrupted compressed native block')
    words=np.ascontiguousarray(np.frombuffer(raw,'u1').reshape(8,n).T).view('<u4').reshape(n,2)
    np.add.accumulate(words[:,0],dtype=np.uint32,out=words[:,0])
    np.bitwise_xor.accumulate(words[:,1],out=words[:,1])
    return words.view(EVIDENCE).reshape(-1)


class Writer:
    def __init__(self,path,guard):
        self.path=Path(path)
        self.index=self.path.with_suffix('.blocks.json')
        self.guard=guard
        self.file=self.path.open('xb')
        self.count=0
        self.blocks=[]
        self.raw=hashlib.sha256()
        self.last=-1

    def append(self,records):
        for start in range(0,len(records),MAX_ROWS):
            rows=np.asarray(records[start:start+MAX_ROWS],dtype=EVIDENCE)
            if not len(rows):
                continue
            ray=rows['ray_index']
            require(int(ray[0])>self.last and (ray[1:]>ray[:-1]).all(),'Invalid native record order')
            payload=encode(rows)
            self.guard(self.path.parent,len(payload)+100_000)
            off=self.file.tell()
            require(self.file.write(payload)==len(payload),'Short compressed native write')
            self.raw.update(rows)
            self.blocks.append(dict(start=self.count,rows=len(rows),offset=off,length=len(payload),
                first=int(ray[0]),last=int(ray[-1]),raw_sha256=hashlib.sha256(rows).hexdigest()))
            self.last=int(ray[-1])
            self.count+=len(rows)

    def close(self,seal=True):
        self.file.close()
        if not seal:
            return None
        data=dict(mode=MODE,rows=self.count,raw_sha256=self.raw.hexdigest(),encoded_sha256=digest(self.path),
                  encoded_bytes=self.path.stat().st_size,blocks=self.blocks)
        save(self.index,data)
        return dict(storage=MODE,record_index=str(self.index.resolve()),record_index_sha256=digest(self.index),
                    raw_sha256=data['raw_sha256'],encoded_sha256=data['encoded_sha256'],encoded_bytes=data['encoded_bytes'])


class Records:
    def __init__(self,span):
        self.span=span
        self.path=Path(span['raw_path'])
        self.n=span['points']
        self.compact=span.get('storage')==MODE
        if not self.compact:
            require(self.path.stat().st_size==self.n*8,'Unexpected raw native length')
            self.mm=np.memmap(self.path,mode='r',dtype=EVIDENCE) if self.n else np.empty(0,EVIDENCE)
            return
        index=Path(span['record_index'])
        require(digest(index)==span['record_index_sha256'],'Changed compressed native index')
        data=json.loads(index.read_bytes())
        require(data['mode']==MODE and data['rows']==self.n and data['raw_sha256']==span['raw_sha256']
                and data['encoded_sha256']==span['encoded_sha256'] and self.path.stat().st_size==data['encoded_bytes'],
                'Changed encoded native metadata')
        self.blocks=data['blocks']
        self.starts=[]
        self.first=[]
        self.ends=[]
        row=pos=0
        last=-1
        for b in self.blocks:
            require(b['start']==row and b['offset']==pos and 0<b['rows']<=MAX_ROWS
                    and b['first']>last and b['last']>=b['first'] and b['length']>0,'Invalid compressed block table')
            self.starts.append(row)
            self.first.append(b['first'])
            self.ends.append(b['last'])
            row+=b['rows']
            pos+=b['length']
            last=b['last']
        require(row==self.n and pos==data['encoded_bytes'],'Incomplete encoded rows')
        self.cached=-1

    def __enter__(self):
        return self

    def __exit__(self,*_):
        if not self.compact:
            del self.mm

    def block(self,i):
        if self.cached!=i:
            b=self.blocks[i]
            with self.path.open('rb') as f:
                f.seek(b['offset'])
                payload=f.read(b['length'])
            rows=decode(payload,b['rows'])
            require(hashlib.sha256(rows).hexdigest()==b['raw_sha256'] and
                    int(rows['ray_index'][0])==b['first'] and int(rows['ray_index'][-1])==b['last'],
                    'Corrupted native decoded block')
            self.payload=rows
            self.cached=i
        return self.payload

    def take(self,rows):
        rows=np.asarray(rows,dtype=np.int64)
        require(((rows>=0)&(rows<self.n)).all(),'Native row unavailable')
        if not self.compact:
            return self.mm[rows].copy()
        result=np.empty(len(rows),EVIDENCE)
        bins=np.searchsorted(self.starts,rows,side='right')-1
        for i in np.unique(bins):
            ids=np.flatnonzero(bins==i)
            result[ids]=self.block(int(i))[rows[ids]-self.starts[int(i)]]
        return result

    def slice(self,start,end):
        require(0<=start<=end<=self.n,'Native slice unavailable')
        if start==end:
            return np.empty(0,EVIDENCE)
        if not self.compact:
            return self.mm[start:end].copy()
        first=bisect_right(self.starts,start)-1
        last=bisect_right(self.starts,end-1)-1
        pieces=[]
        for i in range(first,last+1):
            block=self.block(i)
            offset=self.starts[i]
            pieces.append(block[max(0,start-offset):min(len(block),end-offset)].copy())
        return pieces[0] if len(pieces)==1 else np.concatenate(pieces)

    def windows(self,intervals):
        """Return actual native rows for the requested sorted ray-index ranges."""
        if not self.n:
            return np.empty(0,EVIDENCE)
        if not self.compact:
            from .r09_density_probe import bounds
            ix=bounds(self.mm['ray_index'],intervals)
            parts=[self.mm[l:r].copy() for l,r in ix if r>l]
        else:
            parts=[]
            for low,high in intervals:
                first=int(np.searchsorted(self.ends,low,side='left'))
                last=int(np.searchsorted(self.first,high,side='left'))
                for i in range(first,last):
                    rows=self.block(i)
                    a,b=np.searchsorted(rows['ray_index'],[low,high])
                    if b>a:
                        parts.append(rows[a:b].copy())
        return np.concatenate(parts) if parts else np.empty(0,EVIDENCE)

    def grouped_windows(self,intervals,owners,count):
        """Batch neighborhood requests, decoding each touched block once."""
        groups=[[] for _ in range(count)]
        if not self.n:
            return [np.empty(0,EVIDENCE) for _ in groups]
        if not self.compact:
            from .r09_density_probe import bounds
            pos=bounds(self.mm['ray_index'],intervals)
            for (left,right),owner in zip(pos,owners,strict=True):
                if right>left:
                    groups[int(owner)].append(self.mm[left:right].copy())
        else:
            first=np.searchsorted(self.ends,intervals[:,0],side='left')
            last=np.searchsorted(self.first,intervals[:,1],side='left')
            blocks=set()
            for l,r in zip(first,last,strict=True):
                blocks.update(range(int(l),int(r)))
            for i in sorted(blocks):
                selected=np.flatnonzero((first<=i)&(i<last))
                rows=self.block(i)
                cuts=np.searchsorted(rows['ray_index'],intervals[selected])
                for (l,r),j in zip(cuts,selected,strict=True):
                    if r>l:
                        groups[int(owners[j])].append(rows[l:r].copy())
        return [np.concatenate(parts) if parts else np.empty(0,EVIDENCE) for parts in groups]
