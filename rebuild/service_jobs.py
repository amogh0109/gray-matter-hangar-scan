"""Durable single-GPU jobs. No HTTP, stored bearer secrets or score access."""
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import secrets
import shutil
import subprocess
import sys
import time

from . import runner, split_storage as split

GiB=1024**3
# Site policy, separate from hardware limits. Five retained 787-sized jobs
# need multiple reservations over time even though the GPU is serial.
MIN_DATA=36_000_000_000
MIN_SYSTEM=2*GiB
LIFETIME=7*86400
ACTIVE={"queued","working"}
LAYOUT="trial-p40-gst"


def write(path,value):
    tmp=path.with_suffix(".pending")
    with tmp.open("w",encoding="utf8") as stream:
        json.dump(value,stream,allow_nan=False,indent=2)
        stream.flush()
        os.fsync(stream.fileno())
    for attempt in range(10):
        try:
            tmp.replace(path)
            return
        except PermissionError:
            if attempt==9:
                raise
            time.sleep(.03)


@contextmanager
def exclusive(path):
    """Windows byte-range lock released by the OS even after a process crash."""
    import msvcrt
    with path.open("a+b") as handle:
        handle.seek(0)
        msvcrt.locking(handle.fileno(),msvcrt.LK_NBLCK,1)
        try:
            yield
        finally:
            handle.seek(0)
            msvcrt.locking(handle.fileno(),msvcrt.LK_UNLCK,1)


def token_hash(value):
    return hashlib.sha256(value.encode("ascii")).hexdigest()


def get_state(directory):
    return runner.read_json(directory/"job.json")


def status(directory,state,message,**fields):
    record=get_state(directory)
    record.update(state=state,message=message,updated=time.time(),**fields)
    write(directory/"job.json",record)


def storage_ready(root):
    if split.configured():
        try:
            from .native import sensor_settings
            from .scene_layout import stations
            rays=sensor_settings()[2]["rays_per_station"]
            heads=len(stations())
            if split.capacity(root,rays,heads,runner.MAX_UPLOAD)<750_000_000:
                return False
        except (ValueError,OSError):
            return False
    elif shutil.disk_usage(root).free<MIN_DATA+runner.MAX_UPLOAD:
        return False
    if os.name=="nt":
        import ctypes
        system=Path(os.environ["SystemRoot"]).anchor
        if shutil.disk_usage(system).free<MIN_SYSTEM:
            return False
        # MEMORYSTATUSEX uses two DWORDs followed by seven DWORDLONGs.
        buf=(ctypes.c_uint64*8)()
        buf[0]=ctypes.sizeof(buf)
        if not ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(buf)):
            return False
        if buf[2] < 2500000*1024 or buf[4] < 4500000*1024:
            return False
    try:
        runner.check_space(root,"1/1",runner.MAX_UPLOAD)
    except (ValueError,OSError):
        return False
    return True


def capacity(root):
    if any(get_state(p.parent)["state"] in ACTIVE for p in root.glob("*/job.json")):
        return "busy"
    return "ready" if storage_ready(root) else "capacity"


def admit(root,body,depth_noise_profile="legacy"):
    """Caller holds admission lock. Bytes never enter the public file tree."""
    key=secrets.token_hex(12)
    token=secrets.token_urlsafe(32)
    directory=root/key
    directory.mkdir()
    source=directory/"input.stl"
    try:
        with source.open("xb") as f:
            f.write(body)
            f.flush()
            os.fsync(f.fileno())
        runner.check_source(source)
        now=time.time()
        record=dict(**runner.depth_fields(depth_noise_profile),token_sha256=token_hash(token),created=now,updated=now,
                    expires=now+LIFETIME,state="queued",message="Waiting for worker",
                    upload_sha256=runner.digest(source),upload_bytes=len(body),
                    source_manifest_sha256=runner.digest(runner.ROOT/"files.json"))
        write(directory/"job.json",record)
        return key,token
    except Exception:
        source.unlink(missing_ok=True)
        raise


def worker(directory):
    """Only launch from the service manager, under the GPU lease."""
    state=get_state(directory)
    if state["state"]!="queued":
        return
    source=directory/"input.stl"
    out=directory/"result"
    start=time.monotonic()
    events=[]
    try:
        status(directory,"working","Checking the native survey")
        from .portable.bootstrap import verify
        verify()
        if (runner.digest(runner.ROOT/"files.json")!=state["source_manifest_sha256"]
            or runner.digest(source)!=state["upload_sha256"]):
            raise ValueError("Immutable input changed")
        if not storage_ready(directory):
            raise OSError("Admission headroom changed")
        os.environ["GRAYMATTER_LAYOUT"]=LAYOUT
        runner.local_cache()
        def progress(message):
            elapsed=round(time.monotonic()-start,3)
            # Do not forward exception strings, local paths or worker banners.
            category=("Mobile exploration" if message.startswith("Executing mobile")
                      else "Planning from observations" if message.startswith("Planning")
                      else "Verifying output" if message.startswith("Complete")
                      else "Registering measurements" if "filter" in message.lower()
                      else "Measuring full native grid")
            events.append(dict(elapsed_s=elapsed,message=category))
            status(directory,"working",category)
        choice=state.get("depth_noise_profile","legacy")
        result=runner.run(source,out,progress,profile="1/1",mobile_profile=runner.SAFETY,depth_noise_profile=choice)
        if result.get("mobile_profile")!=runner.SAFETY or result.get("depth_noise_profile","legacy")!=choice:
            raise ValueError("Unexpected camera profile")
        if not result.get("stopped") and not result.get("merged_sha256"):
            raise ValueError("Missing verified stitched cloud")
        receipt=dict(**runner.depth_fields(choice),key=directory.name,endpoint="/scan",method="POST",profile="1/1",
                     mobile_profile=runner.SAFETY,resume=False,progress=events,
                     outputs={k:v for k,v in result.items() if k.endswith("_sha256")},
                     summary_sha256=runner.digest(out/"summary.json"))
        for k in ("source_manifest_sha256","upload_bytes","upload_sha256"):
            receipt[k]=state[k]
        write(out/"request.json",receipt)
        status(directory,"done","Report ready",expires=time.time()+LIFETIME)
    except Exception as exc:
        status(directory,"failed","Job stopped. No unverified result was released.",
               failure=type(exc).__name__)
        clean_interrupted(directory)
    finally:
        source.unlink(missing_ok=True)


def clean_interrupted(directory):
    try:
        split.cleanup(directory/"result")
    except (OSError,ValueError):
        status(directory,"failed","Storage cleanup requires local review.",cleanup_pending=True)


def recover(directory):
    """Call with the lease held. Never restart a partial physical job."""
    out=directory/"result"
    state=get_state(directory)
    if state["state"]!="working":
        return
    try:
        receipt=runner.read_json(out/"request.json")
        if (receipt["key"]!=directory.name or receipt["upload_sha256"]!=state["upload_sha256"]
            or receipt["source_manifest_sha256"]!=state["source_manifest_sha256"]
            or receipt["summary_sha256"]!=runner.digest(out/"summary.json")):
            raise ValueError("Bad receipt")
        summary=runner.read_json(out/"summary.json")
        if any(item.get("depth_noise_profile","legacy")!=state.get("depth_noise_profile","legacy")
               for item in (receipt,summary)):
            raise ValueError("Noise profile changed on recovery")
        if "mission_sha256" in summary:
            from .mission_report import verify
            verify(out,summary)
        if not summary.get("stopped") and runner.digest(split.output(out,"merged.ply"))!=summary["merged_sha256"]:
            raise ValueError("Incomplete cloud")
    except (OSError,ValueError,KeyError):
        status(directory,"failed","Interrupted worker. No partial cloud released. Submit a fresh job.")
        clean_interrupted(directory)
    else:
        status(directory,"done","Recovered verified result",expires=time.time()+LIFETIME)
    (directory/"input.stl").unlink(missing_ok=True)


def dispatch(root):
    # Independent worker lifetime lets a restarted HTTP listener follow the
    # same run. A second worker can never execute under the same lease.
    return subprocess.Popen([sys.executable,"-B","-m","rebuild.private_service","--worker"],
        cwd=runner.ROOT,stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0))


def work_once(root):
    try:
        with exclusive(root/"gpu.lock"):
            for path in sorted(root.glob("*/job.json")):
                item=path.parent
                state=get_state(item)
                if state["state"]=="working":
                    recover(item)
                elif state["state"]=="queued":
                    if time.time()>=state["expires"]:
                        status(item,"failed","Expired before start")
                        (item/"input.stl").unlink(missing_ok=True)
                    else:
                        worker(item)
    except PermissionError:
        # A surviving worker may already hold the lease after HTTP restart.
        return
