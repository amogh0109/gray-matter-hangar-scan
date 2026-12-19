"""Optional NTFS destination for one immutable merged PLY per native job.

Only a locally configured root is trusted. No request or measurement supplies a
path. A private binding ties each random output slot to the primary directory.
"""
import argparse
import ctypes
import hashlib
import json
import os
from pathlib import Path
from . import merged_stream as merged
import re
import secrets
import shutil
import stat

PRIMARY_ENV="GRAYMATTER_PRIMARY_ROOT"
MODE_ENV="GRAYMATTER_MERGED_MODE"
ROOT_ENV="GRAYMATTER_MERGED_ROOT"
EXTRA_ENV="GRAYMATTER_MERGED_RESERVE_MIB"
MiB=1024**2
GiB=1024**3
MARGIN=128*MiB
TAG=".scanlab-volume"
BIND=".scanlab-output"


def streaming():
    mode=os.environ.get(MODE_ENV,"physical")
    if mode not in ("physical","stream") or (mode=="stream" and ROOT_ENV not in os.environ):
        raise ValueError("Stream mode requires a configured split volume")
    return mode=="stream"


def configured():
    streaming()
    return ROOT_ENV in os.environ


def secondary_bytes(payload):
    return merged.allowance(payload+GiB) if streaming() else payload


def extra():
    value=int(os.environ.get(EXTRA_ENV,"512"))
    if value<0:
        raise ValueError("Negative secondary reservation")
    return value*MiB


def safe_dir(path):
    path=Path(path)
    if (os.name!="nt" or not path.is_absolute() or not re.fullmatch("[A-Za-z]:",path.drive)
            or len(path.parts)<2 or any(p in (".","..") or p.endswith((" ",".")) or ":" in p
                                        for p in path.parts[1:])):
        raise ValueError("Require absolute local directories below a drive root")
    for parent in (*reversed(path.parents),path):
        info=parent.lstat()
        if not stat.S_ISDIR(info.st_mode) or info.st_file_attributes & stat.FILE_ATTRIBUTE_REPARSE_POINT:
            raise ValueError("Reparse points and non-directories are not allowed")
    if path.resolve(strict=True)!=path:
        raise ValueError("Redirected directory")
    kernel=ctypes.windll.kernel32
    fs=ctypes.create_unicode_buffer(32)
    flags=ctypes.c_ulong()
    if (kernel.GetDriveTypeW(path.anchor)!=3 or not kernel.GetVolumeInformationW(
            path.anchor,None,0,None,None,ctypes.byref(flags),fs,len(fs))
            or fs.value!="NTFS" or flags.value & 0x80000):
        raise OSError("Require a writable local fixed NTFS volume")
    return path


def regular(path,*,fixed=False):
    info=path.lstat()
    if (not stat.S_ISREG(info.st_mode) or (not fixed and info.st_nlink!=1) or
            info.st_file_attributes & stat.FILE_ATTRIBUTE_REPARSE_POINT):
        raise ValueError("Invalid split artifact")
    return info


def token(path):
    if regular(path).st_size!=32:
        raise ValueError("Invalid volume marker")
    value=path.read_text("ascii")
    if not re.fullmatch("[0-9a-f]{32}",value):
        raise ValueError("Invalid volume token")
    return value


def initialize(primary,destination):
    """Create a new exclusive child only, never adopt an existing directory."""
    path=Path(destination)
    if path.name!="scanlab-merged":
        raise ValueError("Use a dedicated new scanlab-merged child")
    distinct(safe_dir(primary),safe_dir(path.parent))
    path.mkdir()
    try:
        with (path/TAG).open("x",encoding="ascii") as handle:
            handle.write(secrets.token_hex(16))
    except BaseException:
        if not any(path.iterdir()):
            path.rmdir()
        raise


def distinct(primary,secondary):
    # A serial collision conservatively disables split mode.
    if primary.stat().st_dev==secondary.stat().st_dev:
        raise ValueError("Same volume. Unset GRAYMATTER_MERGED_ROOT for single-volume accounting.")


def volumes(primary):
    primary=safe_dir(primary)
    dest=safe_dir(os.environ[ROOT_ENV])
    if dest.name!="scanlab-merged":
        raise ValueError("Uninitialized destination")
    distinct(primary,dest)
    return dest,token(dest/TAG)


def binding(out):
    out=Path(out)
    if not configured():
        raise OSError("Missing configured split destination")
    dest,owner=volumes(out)
    local=token(out/BIND)
    if local[:16]!=owner[:16]:
        raise ValueError("Different secondary volume")
    info=out.stat()
    key=hashlib.sha256(f"{owner}:{info.st_dev}:{info.st_ino}:{local}".encode()).hexdigest()
    return dest/key


def primary(default):
    """Optional paired primary for a clean install whose local caches live elsewhere."""
    if PRIMARY_ENV not in os.environ:
        return default
    path=safe_dir(os.environ[PRIMARY_ENV])
    if not configured() or path.name!="scanlab-primary" or token(path/TAG)!=volumes(path)[1]:
        raise ValueError("Use the initialized primary paired with the selected secondary")
    return path


def init_primary(parent):
    parent=safe_dir(parent)
    _,owner=volumes(parent)
    path=parent/"scanlab-primary"
    path.mkdir()
    with (path/TAG).open("x",encoding="ascii") as handle:
        handle.write(owner)
    return path


def bind(out):
    out=Path(out)
    if configured():
        _,owner=volumes(out)
        for name in ["merged.ply","merged.ply.tmp","scan.ply.part",".measured","summary.json"]:
            if os.path.lexists(out/name):
                raise FileExistsError("Require fresh native job directory")
        with (out/BIND).open("x",encoding="ascii") as handle:
            handle.write(owner[:16]+secrets.token_hex(8))


def enabled(out):
    return os.path.lexists(Path(out)/BIND)


def output(out,name):
    """Resolve only the one explicitly allowed external file, never arbitrary paths."""
    out=Path(out)
    if name!="merged.ply" or not enabled(out):
        return out/name
    slot=binding(out)
    if os.path.lexists(slot):
        safe_dir(slot)
    path=slot/name
    index=slot/merged.INDEX
    if os.path.lexists(index):
        if os.path.lexists(path):
            raise ValueError("Ambiguous merged output")
        return merged.load(out,index)
    if os.path.lexists(path):
        regular(path)
        if (out/"summary.json").is_file() and "merged_index_sha256" in json.loads((out/"summary.json").read_bytes()):
            raise ValueError("Missing verified PLY index")
    return path


def available(path):
    # GetDiskFreeSpaceExW's first counter respects per-user disk quotas.
    count=ctypes.c_uint64()
    if not ctypes.windll.kernel32.GetDiskFreeSpaceExW(str(path),ctypes.byref(count),None,None):
        raise OSError("Volume capacity unavailable")
    return min(count.value,shutil.disk_usage(path).free)


def budget(rays,heads,cap,upload=0):
    from .native import MIN_FREE,concurrent_reserve
    from .native_stream import phase_bytes
    if upload<0:
        raise ValueError("Negative upload")
    phases=phase_bytes(rays,heads,cap=cap)
    phases["drive"]-=12*cap
    return {k:v+MIN_FREE+concurrent_reserve()+upload for k,v in phases.items()}, MIN_FREE+extra()+secondary_bytes(12*cap)+GiB


def capacity(primary,rays,heads,upload=0):
    from .native import MAX_POINTS
    dest,_=volumes(primary)
    a,b=available(primary),available(dest)
    def fits(n):
        phases,merged=budget(rays,heads,n,upload)
        return max(phases.values())<=a and merged<=b
    if not fits(MAX_POINTS):
        raise OSError("Insufficient native reservation on primary or merged volume")
    lo,hi=MAX_POINTS,rays*heads
    while lo<hi:
        mid=(lo+hi+1)//2
        if fits(mid):
            lo=mid
        else:
            hi=mid-1
    return lo


def guard_pair(primary,primary_bytes,secondary_bytes):
    from .native import MIN_FREE,concurrent_reserve
    dest,_=volumes(primary)
    if (min(primary_bytes,secondary_bytes)<0 or
        available(primary)<MIN_FREE+concurrent_reserve()+primary_bytes or
        available(dest)<MIN_FREE+extra()+secondary_bytes):
        raise OSError("Native primary or merge reserve unavailable")


def mobile_ready(out,fixed_count,raw_bound):
    try:
        if not enabled(out) or min(fixed_count,raw_bound)<0:
            return False
        guard_pair(out,40*raw_bound+MARGIN,secondary_bytes(12*(fixed_count+raw_bound))+MARGIN)
        return True
    except (ValueError,OSError,KeyError):
        return False


def merge_stream(out,offset,n,arrays):
    """One sequential copy. Exclusive slot, recheck before every chunk, NTFS rename."""
    out=Path(out)
    slot=binding(out)
    if streaming():
        def check():
            guard_pair(out,MARGIN,secondary_bytes(12*n)+GiB)
        check()
        slot.mkdir()
        try:
            data=merged.build(out,offset=offset,count=n,check=check)
            check()
            temp=slot/"merged.ply.tmp"
            with temp.open("xb") as stream:
                stream.write(data)
                stream.flush()
                os.fsync(stream.fileno())
            check()
            temp.rename(slot/merged.INDEX)
        except BaseException:
            cleanup_merge(out)
            raise
        return
    final=slot/"merged.ply"
    temp=slot/"merged.ply.tmp"
    header=('ply\nformat binary_little_endian 1.0\ncomment metres Z up\n'
            f'element vertex {n}\nproperty float x\nproperty float y\nproperty float z\nend_header\n').encode()
    if n<0 or offset<0:
        raise ValueError("Invalid merge bounds")
    left=12*n+len(header)
    guard_pair(out,MARGIN,left+MARGIN)
    slot.mkdir()
    try:
        with temp.open("xb") as dst,(out/"scan.ply").open("rb") as src:
            def emit(data):
                nonlocal left
                for i in range(0,len(data),4*MiB):
                    block=data[i:i+4*MiB]
                    if len(block)>left:
                        raise OSError("Excess merged records")
                    guard_pair(out,MARGIN,left+MARGIN)
                    left-=dst.write(block)
            emit(header)
            src.seek(offset)
            while block:=src.read(4*MiB):
                emit(block)
            for xyz in arrays:
                if xyz.size:
                    emit(memoryview(xyz.astype("<f4",order="C",copy=False)).cast("B"))
            if left:
                raise OSError("Incomplete merged records")
            dst.flush()
            os.fsync(dst.fileno())
        guard_pair(out,MARGIN,MARGIN)
        temp.rename(final)  # Windows refuses to replace an existing destination.
    except BaseException:
        cleanup_merge(out)
        raise


def cleanup_merge(out):
    """Only under the worker lease, on failure or after a process died."""
    slot=binding(out)
    if not os.path.lexists(slot):
        return
    safe_dir(slot)
    temp=slot/"merged.ply.tmp"
    if os.path.lexists(temp):
        regular(temp)
        temp.unlink()
    if not any(slot.iterdir()):
        slot.rmdir()


def cleanup_survey(out):
    """Discard transient native scratch only. Preserve sealed outputs and evidence."""
    out=Path(out)
    safe_dir(out)
    token(out/BIND)
    scratch=out/".measured"
    if os.path.lexists(scratch):
        safe_dir(scratch)
        for p in scratch.iterdir():
            if re.fullmatch(r"S(?:0[1-9]|1[1-9]|20)\.(?:candidate|ranges)",p.name):
                regular(p)
                p.unlink()
        if not any(scratch.iterdir()):
            scratch.rmdir()
    partial=out/"scan.ply.part"
    if os.path.lexists(partial):
        regular(partial)
        partial.unlink()


def cleanup(out):
    if enabled(out):
        cleanup_survey(out)
        cleanup_merge(out)


def workload(folder,source,rays,heads):
    """Receipt-only forecast. Never passed to acquisition, planning or fusion."""
    from . import runner
    runner.check_source(source)
    receipt=runner.read_json(folder/"request.json")
    summary=runner.read_json(folder/"summary.json")
    scan=runner.read_json(folder/"run.json")
    acq=scan["acquisition"]
    n=acq["candidate_count"]
    if not (receipt["upload_sha256"]==runner.digest(source)
        and receipt["upload_bytes"]==source.stat().st_size
        and receipt["summary_sha256"]==runner.digest(folder/"summary.json")
        and receipt["outputs"]["run_sha256"]==summary["run_sha256"]==runner.digest(folder/"run.json")
        and receipt["outputs"]["merged_sha256"]==summary["merged_sha256"]
        and not receipt["resume"] and receipt["mobile_profile"]==summary["mobile_profile"]==runner.SAFETY
        and receipt["profile"]==scan["profile"]=="1/1" and scan["layout"]=="trial-p40-gst"
        and rays==acq["rays_per_station"] and heads==len(scan["stations"])
        and n==scan["points"]+acq["fixture_rejected"] and scan["points"]==summary["points"]
        and summary["merged_points"]==scan["points"]+summary["mobile_points"]
        and 0<=n<=rays*heads):
        raise ValueError("Workload, input or receipt mismatch")
    return dict(upload_bytes=receipt["upload_bytes"],upload_sha256=receipt["upload_sha256"],
                candidates=n,fixed=scan["points"],merged=summary["merged_points"],
                measured_raster_bytes=acq["max_raster_bytes"])


def main():
    from . import runner
    from .native import sensor_settings
    from .scene_layout import stations
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("primary",type=Path)
    cli.add_argument("--initialize",type=Path)
    cli.add_argument("--initialize-primary",action="store_true",help="Create dedicated primary below the supplied parent")
    cli.add_argument("--receipt",type=Path,help="Completed native Safety job directory")
    cli.add_argument("--input",type=Path,help="Original STL for receipt hash verification")
    cli.add_argument("--candidates",type=int,default=750_000_000)
    args=cli.parse_args()
    if bool(args.receipt)!=bool(args.input) or (args.receipt and (args.initialize or args.initialize_primary)):
        cli.error("Use --receipt and --input together in read-only mode")
    if args.initialize:
        initialize(args.primary,args.initialize)
        os.environ[ROOT_ENV]=str(args.initialize)
    if not configured():
        cli.error("Set GRAYMATTER_MERGED_ROOT or specify --initialize")
    if args.initialize_primary:
        args.primary=init_primary(args.primary)
    dest,_=volumes(args.primary)
    os.environ["GRAYMATTER_LAYOUT"]="trial-p40-gst"
    rays=sensor_settings()[2]["rays_per_station"]
    heads=len(stations())
    prior=workload(args.receipt,args.input,rays,heads) if args.receipt else None
    if prior:
        args.candidates=prior["candidates"]
    phases,merged=budget(rays,heads,args.candidates,runner.MAX_UPLOAD)
    a,b=available(args.primary),available(dest)
    try:
        maximum=capacity(args.primary,rays,heads,runner.MAX_UPLOAD)
    except OSError:
        maximum=0
    print(json.dumps(dict(schema="scanlab-split-v1",mode="stream" if streaming() else "physical",receipt_workload=prior,
            private_disk_threshold_fits=maximum>=750_000_000,max_candidates=maximum,
            primary_free=a,secondary_free=b,primary_phases=phases,
            merged_required=merged,secondary_concurrency=extra(),primary_margin=a-max(phases.values()),
            secondary_margin=b-merged,candidates=args.candidates),indent=2))
    if a<max(phases.values()) or b<merged:
        raise SystemExit("Capacity unavailable")


if __name__=="__main__":
    main()
