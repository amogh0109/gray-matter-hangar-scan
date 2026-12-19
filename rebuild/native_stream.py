"""One temporary raster at a time, then a bounded pass over foreground measurements only."""
import time
import shutil
import numpy as np
from .native import EVIDENCE, MIN_FREE, concurrent_reserve, MAX_POINTS, COLUMNS, guard, project
from . import split_storage as split
from .engine_scene import HANGAR, stl_bytes, model_from_meshes


# Extra headroom for depth images, camera, mobile returns, audit and map.
# Separate from the 4 GiB free-space floor and any concurrent-job reserve.
MOBILE_BUDGET = 4 * 1024**3


def phase_bytes(rays, heads, *, cap=MAX_POINTS):
    if not 0<rays<=2**32 or not 0<heads<=16:
        raise ValueError("Unsupported ray index or sensor count")
    if cap < 0:
        raise ValueError("Negative candidate bound")
    # Navigation arrays persist. Allow 2 MiB per station for axis vectors,
    # stride rounding and file headers, plus 512 MiB for support and logs.
    common = heads*(4*((rays+255)//256)+2*1024**2)+512*1024**2
    # Each .ranges file closes and is unlinked before the next station.
    # All candidates close before mobile execution. Even if every record
    # survives, no merge occurs until the .measured directory is gone.
    return dict(acquire=common+4*rays+8*cap,
                stitch=common+28*cap,
                drive=common+32*cap+MOBILE_BUDGET)


def required_bytes(rays,heads,*,cap=MAX_POINTS):
    return max(phase_bytes(rays,heads,cap=cap).values())


def disk_limit(free,rays,heads):
    """No sampling cap. Size for actual disk, refuse incomplete runs before sealing."""
    available=free-MIN_FREE
    if available < required_bytes(rays,heads):
        raise OSError("Insufficient space for baseline native reservation")
    # Invert the exact phase budget, keeping the admission and abort checks
    # consistent when either the raw station or the final merge dominates.
    low,high=0,rays*heads
    while low < high:
        mid=(low+high+1)//2
        if required_bytes(rays,heads,cap=mid)<=available:
            low=mid
        else:
            high=mid-1
    return low


def admission(out,rays,heads,upload=0):
    if split.configured():
        return split.capacity(out,rays,heads,upload)
    guard(out,required_bytes(rays,heads)+upload)


def drive_guard(out,cloud_bytes,extra=0):
    if split.configured():
        split.guard_pair(out,MOBILE_BUDGET+extra,split.secondary_bytes(cloud_bytes)+split.GiB)
    else:
        guard(out,MOBILE_BUDGET+extra+cloud_bytes)


def foreground_blocks(filt,pose,raw,columns,rows):
    from .native import buffer_count
    starts=range(0,columns,COLUMNS)
    if buffer_count()==2:
        from .native_buffers import foreground
        yield from foreground(filt,pose,raw,starts,COLUMNS,columns,rows)
    else:
        for k in starts:
            n=min(COLUMNS,columns-k)
            block=np.fromfile(raw,dtype="<f4",count=n*rows).reshape(n,rows)
            yield k,block,filt.select(pose,k*rows,block)


class Collector:
    def __init__(self,out,grid,progress,heads,fixture_radius=.20,*,supports=False):
        from .mobile_clearance import StaticSupport
        self.out=out
        self.scratch=out/".measured"
        self.grid=grid
        self.supports=supports
        self.radius=fixture_radius
        rays=len(grid[0])*len(grid[1])
        self.capacity=(split.capacity(out,rays,heads) if split.enabled(out) else
                       disk_limit(shutil.disk_usage(out).free-concurrent_reserve(),rays,heads))
        progress(f"Space for {self.capacity:,} candidates. No truncation.")
        self.progress=progress
        self.support=StaticSupport()
        self.building=model_from_meshes({"hangar":stl_bytes(HANGAR)})
        self.candidates=0
        self.filter_wall_s=0.
        self.max_spool_bytes=0

    def reduce(self,sid,pose):
        """Consume only noisy range rows and the measured plane registration."""
        from .native_sensor import MapFilter
        started=time.monotonic()
        az,el=self.grid
        # Other head estimates are still unknown. Reject them at the final pass.
        filt=MapFilter(self.building,[pose],az,el)
        spool=self.scratch/f"S{sid:02}.ranges"
        self.max_spool_bytes=max(self.max_spool_bytes,spool.stat().st_size)
        with spool.open("rb") as raw,(self.scratch/f"S{sid:02}.candidate").open("xb") as saved:
            for start,block,selected in foreground_blocks(filt,pose,raw,len(az),len(el)):
                guard(self.out,8*len(selected))
                cols=az[start:start+COLUMNS]
                self.support.add(sid,pose.origin,pose.rotation,cols,el,block)
                off=start*len(el)
                self.candidates+=len(selected)
                if self.candidates>self.capacity:
                    raise OSError("Native candidate limit reached. Refusing incomplete survey.")
                rec=np.empty(len(selected),dtype=EVIDENCE)
                rec["ray_index"]=selected+off
                rec["range_m"]=block.ravel()[selected]
                rec.tofile(saved)
            if raw.read(1):
                raise ValueError("Excess native raster data")
        spool.unlink()
        if split.enabled(self.out):
            split.guard_pair(self.out,0,split.secondary_bytes(12*max(self.candidates,MAX_POINTS))+split.GiB)
        self.filter_wall_s+=time.monotonic()-started
        self.progress(f"S{sid:02} raster released after map filter. {self.candidates:,} candidates to date")

    def finish(self,estimates):
        az,el=self.grid
        tables=np.cos(az),np.sin(az),np.cos(el),np.sin(el)
        heads=np.stack([p.origin for _,p,_,_ in estimates])
        if self.supports:
            from research.industrial.p40_gst_checks import keep_measured
            # A conservative three-residual allowance on top of a 5 mm
            # installation allowance. Uses measured registration residuals only.
            self.margin=.005+3*max(p.rms_m for _,p,_,_ in estimates)
        stations=[]
        n=0
        def header(count):
            return ('ply\nformat binary_little_endian 1.0\ncomment metres Z up'+
                    ' '*(12-len(str(count)))+f'\nelement vertex {count}\nproperty float x\nproperty float y\nproperty float z\nend_header\n').encode()
        temp=self.out/"scan.ply.part"
        with temp.open("xb") as cloud:
            cloud.write(header(0))
            for sid,pose,valid,nav in estimates:
                initial=n
                lines=[]
                path=self.scratch/f"S{sid:02}.candidate"
                filename=f"evidence/S{sid:02}.bin"
                with path.open("rb") as raw,(self.out/filename).open("xb") as saved:
                    while True:
                        records=np.fromfile(raw,dtype=EVIDENCE,count=250000)
                        if not len(records):
                            break
                        guard(self.out,20*len(records))
                        xyz=project(tables,records["ray_index"],records["range_m"],pose)
                        # Bound candidate heads by the chunk extent before exact Euclidean testing.
                        lo=np.array([c.min() for c in xyz.T])
                        hi=np.array([c.max() for c in xyz.T])
                        nearby=heads[((heads>=lo-self.radius)&(heads<=hi+self.radius)).all(axis=1)]
                        if self.supports:
                            ext=np.array([.54,.54,1.66])+self.margin
                            if ((heads>=lo-ext)&(heads<=hi+ext)).all(axis=1).any():
                                keep=keep_measured(xyz,heads,self.margin)
                                xyz,records=xyz[keep],records[keep]
                        elif len(nearby):
                            keep=np.ones(len(xyz),dtype=bool)
                            for head in nearby:
                                subset=np.flatnonzero(np.abs(xyz[:,0]-head[0])<=self.radius)
                                keep[subset] &= np.linalg.norm(xyz[subset]-head,axis=1)>self.radius
                            xyz,records=xyz[keep],records[keep]
                        if len(xyz):
                            lines.append(xyz[len(xyz)//2].tolist())
                        xyz.tofile(cloud)
                        records.tofile(saved)
                        n+=len(records)
                stations.append(dict(id=sid,xyz=pose.origin.tolist(),inverted=bool(pose.rotation[2,2]<0),
                    rotation=pose.rotation.tolist(),points=n-initial,offset=initial,
                    lines=lines[::max(1,(len(lines)+47)//48)],evidence=nav,retained=filename,
                    valid=valid,planeRmsM=pose.rms_m,planeInliers=pose.inliers))
                path.unlink()
            cloud.seek(0)
            cloud.write(header(n))
        self.support.save(self.out)
        temp.replace(self.out/"scan.ply")
        return stations,n

