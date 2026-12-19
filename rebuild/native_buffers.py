"""Optional two-stream Warp transfers. Same device kernels and ray order."""
from collections import deque
import numpy as np
from .native_sensor import DEVICE,acquire,select_foreground,matrix,wp


class Slot:
    def __init__(self,size,filtering):
        self.stream=wp.Stream(DEVICE)
        self.host=wp.empty(size,dtype=wp.float32,device="cpu",pinned=True)
        self.depth=wp.empty(size,dtype=wp.float32,device=DEVICE)
        if filtering:
            self.flags=wp.empty(size,dtype=wp.uint8,device=DEVICE)
            self.keep=wp.empty(size,dtype=wp.uint8,device="cpu",pinned=True)


def pipeline(starts,size,filtering,submit,receive):
    """Yield borrowed buffers in order. The consumer must finish each before advancing."""
    slots=[Slot(size,filtering) for _ in range(2)]
    wp.synchronize_device(DEVICE)
    pending=deque()
    try:
        for j,start in enumerate(starts):
            s=slots[j%2]
            if len(pending)==2:
                previous,k,n=pending.popleft()
                wp.synchronize_stream(previous.stream)
                yield receive(previous,k,n)
            with wp.ScopedStream(s.stream):
                n=submit(s,start)
            pending.append((s,start,n))
        for s,k,n in pending:
            wp.synchronize_stream(s.stream)
            yield receive(s,k,n)
    finally:
        for s in slots:
            wp.synchronize_stream(s.stream)


def exposures(station,starts,width,columns):
    rows=station.rows
    if columns*rows>2**32:
        raise ValueError("Ray number exceeds uint32")
    def submit(s,k):
        n=rows*min(width,columns-k)
        args=station.optics+[wp.int64(k*rows)]+station.noise+[s.depth]
        wp.launch(acquire,dim=n,inputs=args,device=DEVICE,stream=s.stream)
        wp.copy(s.host,s.depth,count=n,stream=s.stream)
        return n
    def receive(s,k,n):
        return k,s.host.numpy()[:n].reshape(-1,rows)
    yield from pipeline(starts,width*rows,False,submit,receive)


def foreground(filt,pose,raw,starts,width,columns,rows):
    args=[filt.mesh.id,wp.vec3(*pose.origin),matrix(pose.rotation),filt.heads,len(filt.heads)]
    def submit(s,k):
        n=rows*min(width,columns-k)
        received=raw.readinto(memoryview(s.host.numpy()[:n]).cast("B"))
        if received!=4*n:
            raise IOError("Truncated measured raster")
        wp.copy(s.depth,s.host,count=n,stream=s.stream)
        s.flags.zero_()
        call=args+filt.grid+[wp.int64(k*rows),s.depth,s.flags]
        wp.launch(select_foreground,dim=n,inputs=call,device=DEVICE,stream=s.stream)
        wp.copy(s.keep,s.flags,count=n,stream=s.stream)
        return n
    def receive(s,k,n):
        return k,s.host.numpy()[:n].reshape(-1,rows),np.flatnonzero(s.keep.numpy()[:n])
    yield from pipeline(starts,width*rows,True,submit,receive)
