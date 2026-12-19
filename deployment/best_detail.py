"""Bounded spatial queries against the sealed, read-only R15 aggregate."""
from functools import lru_cache
import hashlib
import json
from pathlib import Path
import struct
import threading

import numpy as np


FINAL = Path("E:/GrayMatter-runs/r15-final-20261218-1758")
MAX_DISPLAY = 450_000
MAX_BLOCKS = 240


def bounded(points, count):
    if len(points) <= count:
        return points
    return points[np.linspace(0,len(points)-1,count,dtype=np.int64)]


class ArchiveDetail:
    def __init__(self, directory):
        self.directory = directory
        self.gate = threading.BoundedSemaphore(1)
        self.index = None

    def prepare(self):
        if self.index is not None:
            return
        receipt = json.loads((self.directory/"index-receipt.json").read_bytes())
        original = json.loads((FINAL/"aggregate-export.json").read_bytes())
        archive = FINAL/original["file"]
        if (receipt["source_sha256"] != original["sha256"] or receipt["source_bytes"] != archive.stat().st_size
                or receipt["total_rows"] != original["point_count"]):
            raise ValueError("Archived source mismatch")
        path = self.directory/"blocks.npz"
        with path.open("rb") as stream:
            if hashlib.file_digest(stream,"sha256").hexdigest() != receipt["index_sha256"]:
                raise ValueError("Spatial index digest mismatch")
        with np.load(path,allow_pickle=False) as data:
            index = {name: data[name] for name in ("starts","counts","kinds","lower","upper")}
        samples = []
        for name,count in zip(("fixed","wrist"),receipt["dense_counts"]):
            sample = self.directory/f"{name}.dense.xyz"
            if sample.stat().st_size != count*12:
                raise ValueError("Spatial sample length mismatch")
            samples.append(np.memmap(sample,mode="r",dtype="<f4",shape=(count,3)))
        self.archive, self.receipt, self.index, self.samples = archive,receipt,index,samples

    @staticmethod
    def inside(rows, low, high):
        return ((rows[:,0]>=low[0]) & (rows[:,0]<=high[0]) &
                (rows[:,1]>=low[1]) & (rows[:,1]<=high[1]) &
                (rows[:,2]>=low[2]) & (rows[:,2]<=high[2]))

    @lru_cache(maxsize=6)
    def query(self, x, y, z, radius, native):
        self.prepare()
        center = np.asarray([x,y,z],float)
        low, high = center-radius, center+radius
        if native:
            arrays, available, complete = self.native(low,high)
            mode = "native-region" if complete else "native-block-sample"
        else:
            arrays = []
            available = []
            for rows in self.samples:
                ids = np.flatnonzero(self.inside(rows,low,high))
                available.append(len(ids))
                arrays.append(rows[bounded(ids,MAX_DISPLAY)])
            mode = "dense-sample"
            complete = False
        # Give each measurement source a share, then use remaining capacity.
        total = sum(map(len,arrays))
        if total > MAX_DISPLAY:
            allocations = [min(len(a), max(1, int(MAX_DISPLAY*len(a)/total))) for a in arrays]
            arrays = [bounded(array,n) for array,n in zip(arrays,allocations)]
        meta = {"source_sha256":self.receipt["source_sha256"],"mode":mode,
                "source_rows":available,"shown_rows":[len(a) for a in arrays],
                "all_region_rows":complete and sum(available)==sum(map(len,arrays)),
                "center":[x,y,z],"radius":radius}
        header = json.dumps(meta,separators=(",",":")).encode()
        header += b" "*(-len(header)%4)
        return struct.pack("<I",len(header))+header+b"".join(np.ascontiguousarray(a,dtype="<f4").tobytes() for a in arrays)

    def native(self, low, high):
        index = self.index
        candidates = np.flatnonzero((index["upper"]>=low).all(axis=1)&(index["lower"]<=high).all(axis=1))
        complete = len(candidates)<=MAX_BLOCKS
        # Bound disk reads while preserving sampling across both sensor sources.
        if not complete:
            groups = [candidates[index["kinds"][candidates]==kind] for kind in (0,1)]
            quotas = [min(len(group),MAX_BLOCKS//2) for group in groups]
            left = MAX_BLOCKS-sum(quotas)
            for kind,group in enumerate(groups):
                extra = min(left,len(group)-quotas[kind])
                quotas[kind] += extra
                left -= extra
            candidates = np.sort(np.concatenate([bounded(group,quota) for group,quota in zip(groups,quotas) if quota]))
        chunks = [[],[]]
        counts = [0,0]
        with self.archive.open("rb") as stream:
            for block in candidates:
                stream.seek(self.receipt["header_bytes"]+int(index["starts"][block])*12)
                count = int(index["counts"][block])
                rows = np.frombuffer(stream.read(count*12),dtype="<f4").reshape(-1,3)
                if len(rows)!=count:
                    raise ValueError("Incomplete native block")
                selected = rows[self.inside(rows,low,high)]
                kind = int(index["kinds"][block])
                counts[kind] += len(selected)
                if len(selected):
                    chunks[kind].append(selected)
        arrays = [np.concatenate(parts,axis=0) if parts else np.empty((0,3),dtype="<f4") for parts in chunks]
        return arrays,counts,complete
