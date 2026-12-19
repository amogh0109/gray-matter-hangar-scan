"""Read-only, seekable binary PLY from sealed world-frame measurements.

The secondary file contains hashes and counts, never alternate geometry,
input paths, transformations or replacement points.
"""
from contextlib import ExitStack
import hashlib
import io
import json
import os
from pathlib import Path
import re
from types import SimpleNamespace

BLOCK=4*1024**2
INDEX="merged.ply.index"
VERSION="xyz-f32le-v1"
INPUTS=("scan.ply","mobile.ply")


def header(n):
    return ("ply\nformat binary_little_endian 1.0\ncomment metres Z up\n"
            f"element vertex {n}\nproperty float x\nproperty float y\nproperty float z\nend_header\n").encode()


def allowance(payload):
    """Maximum index bytes for the stated combined XYZ payload."""
    return 4096+72*((payload+256+BLOCK-1)//BLOCK)


def inspect(stream):
    size=os.fstat(stream.fileno()).st_size
    prefix=stream.read(256)
    match=re.match(rb"ply\nformat binary_little_endian 1\.0\ncomment metres Z up *\n"
                   rb"element vertex ([0-9]{1,12})\nproperty float x\nproperty float y\nproperty float z\nend_header\n",
                   prefix)
    if not match or size!=match.end()+12*int(match[1]):
        raise ValueError("Invalid measured binary XYZ layout")
    return int(match[1]),match.end()


class Sources(ExitStack):
    def __init__(self,out):
        from .split_storage import regular
        super().__init__()
        self.files=[]
        try:
            for name in INPUTS:
                path=Path(out)/name
                regular(path,fixed=name=='scan.ply')
                self.files.append(self.enter_context(path.open("rb")))
            self.rows,self.offsets=zip(*(inspect(f) for f in self.files))
            self.header=header(sum(self.rows))
            self.size=len(self.header)+12*sum(self.rows)
        except BaseException:
            self.close()
            raise

    def chunk(self,i):
        start=i*BLOCK
        end=min(start+BLOCK,self.size)
        data=self.header[start:end]
        pos=len(self.header)
        for f,n,offset in zip(self.files,self.rows,self.offsets):
            left=max(start,pos)
            right=min(end,pos+12*n)
            if left<right:
                f.seek(offset+left-pos)
                data+=f.read(right-left)
            pos+=12*n
        if len(data)!=end-start:
            raise OSError("Truncated source payload")
        return data


def build(out,*,offset=None,count=None,check=None):
    """Hash the exact download, including all cross-segment boundaries."""
    with Sources(out) as src:
        if ((offset is not None and offset!=src.offsets[0]) or
                (count is not None and count!=sum(src.rows))):
            raise ValueError("Fusion and measured counts disagree")
        hashes=[]
        digest=hashlib.sha256()
        for i in range((src.size+BLOCK-1)//BLOCK):
            if check and i%32==0:
                check()
            block=src.chunk(i)
            hashes.append(hashlib.sha256(block).hexdigest())
            digest.update(block)
        data=json.dumps(dict(schema=VERSION,rows=src.rows,sha256=digest.hexdigest(),
                             blocks=hashes),separators=(",",":")).encode("ascii")
        if len(data)>allowance(src.size):
            raise ValueError("Index exceeds reservation")
        return data


class Reader(io.RawIOBase):
    def __init__(self,cloud):
        super().__init__()
        self.source=Sources(cloud.out)
        self.cloud=cloud
        self.position=0
        self.cached=None
        if self.source.rows!=cloud.rows:
            self.close()
            raise OSError("Changed measured counts")

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.position

    def seek(self,pos,whence=0):
        if whence not in (0,1,2):
            raise ValueError("Invalid seek mode")
        n=(0,self.position,self.source.size)[whence]+pos
        if n<0:
            raise ValueError("Negative seek")
        self.position=n
        return n

    def readinto(self,b):
        view=memoryview(b).cast("B")
        done=0
        while done<len(view) and self.position<self.source.size:
            i,j=divmod(self.position,BLOCK)
            if self.cached!=i:
                block=self.source.chunk(i)
                if hashlib.sha256(block).hexdigest()!=self.cloud.blocks[i]:
                    raise OSError("Merged PLY integrity failure")
                self.data=block
                self.cached=i
            n=min(len(view)-done,len(self.data)-j)
            view[done:done+n]=memoryview(self.data)[j:j+n]
            self.position+=n
            done+=n
        return done

    def close(self):
        if hasattr(self,"source"):
            self.source.close()
        super().close()


class Cloud:
    """Minimal read-only product API shared by verification, ZIP and HTTP."""
    name="merged.ply"
    stem="merged"
    suffix=".ply"

    def __init__(self,out,data):
        self.out=Path(out)
        self.index_digest=hashlib.sha256(data).hexdigest()
        with Sources(out) as src:
            self.size=src.size
            self.rows=src.rows
            self.layout=(sum(src.rows),len(src.header))
        record=json.loads(data)
        if not isinstance(record,dict):
            raise ValueError("Malformed index")
        self.blocks=record.get("blocks")
        self.digest=record.get("sha256")
        if (record.get("schema")!=VERSION or record.get("rows")!=list(self.rows)
                or not isinstance(self.blocks,list)
                or len(self.blocks)!=(self.size+BLOCK-1)//BLOCK
                or any(not isinstance(h,str) or not re.fullmatch("[0-9a-f]{64}",h)
                       for h in [self.digest,*self.blocks])):
            raise ValueError("Bad merged PLY index")

    def open(self,mode="rb"):
        if mode!="rb":
            raise ValueError("Read only")
        return io.BufferedReader(Reader(self),buffer_size=256*1024)

    def stat(self):
        return SimpleNamespace(st_size=self.size)

    def is_file(self):
        return True

    def exists(self):
        return True

    def is_symlink(self):
        return False


def load(out,index):
    from .split_storage import regular
    size=regular(index).st_size
    payload=sum(regular(out/p,fixed=p=='scan.ply').st_size for p in INPUTS)
    if size>allowance(payload):
        raise ValueError("Excess index data")
    result=Cloud(out,index.read_bytes())
    summary=out/"summary.json"
    if summary.is_file():
        record=json.loads(summary.read_bytes())
        if (result.index_digest!=record.get("merged_index_sha256") or
                result.digest!=record.get("merged_sha256")):
            raise ValueError("Unverified PLY index or digest")
    return result
