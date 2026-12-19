"""Loopback development runner. Independent job URLs, one scan at a time."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import re
import json
import secrets
import shutil
import threading
import traceback
import time
from urllib.parse import urlsplit

from . import split_storage as split
from .runner import ROOT, HERE, HANGAR, AIRCRAFT, RUNS, MAX_UPLOAD, PROFILES, check_source, check_space, isolated_run
from .display import product, guides
from .runner import depth_fields,SAFETY,REFERENCE,MOBILE_PROFILES,mobile_settings,FRAME_NAME, read_json, validate_stage, fixed_files, storage

THREE = ROOT / "vendor" / "three"
if not THREE.is_dir():
    THREE = ROOT / "node_modules" / "three"
STATIC = {
    "/": HERE / "index.html", "/viewer.js": HERE / "viewer.js",
    "/onboard.js": HERE / "onboard.js",
    "/style.css": HERE / "style.css", "/sensors.json": HERE / "sensors.json",
    "/p40-used.json": ROOT / "research/industrial/p40-used.json",
    "/p40-energy.json": ROOT/"research/industrial/p40-safety-2026-12-17/p40-energy.json",
    "/p40-control.json": ROOT/"research/industrial/p40-safety-2026-12-17/p40-control.json",
    "/energy_config.json": HERE/"energy_config.json",
    "/safety-sensors.json": ROOT/"research/industrial/gst-audit-2026-12-17/safety-sensors-v2.json",
    "/depth-envelope-v1.json": HERE/"depth-envelope-v1.json",
    "/mobile_config.json": HERE / "mobile_config.json",
    "/three.module.js": THREE / "build/three.module.js",
    "/three.core.js": THREE / "build/three.core.js",
    "/OrbitControls.js": THREE / "examples/jsm/controls/OrbitControls.js",
    "/STLLoader.js": THREE / "examples/jsm/loaders/STLLoader.js",
    "/hangar.stl": HANGAR,
}
ALLOWED = re.compile(r"/runs/([a-f0-9]{24})/((?:status|summary|run|proposal|mobile|fusion|live|fixed-stage|physics-seating|mobile-physics-seating|request|instrument|safety-sensors|energy|mission)\.json|"
                     r"(?:scan|mobile|merged)\.ply|(?:display|mobile|mobile-physics-motion)\.bin|mobile_evidence\.npz|evidence/S(?:0[1-9]|1[1-9]|20)\.(?:npz|bin)|evidence/mobile_support\.npz|"
                     rf"bundle\.zip|timing\.json|camera/(?:latest\.jpg|latest\.json|index\.json|{FRAME_NAME}))")
BUSY = threading.Lock()
JOBS = {}


def folder_for(key):
    standard = RUNS / key
    if standard.exists():
        return standard
    return storage("1/1") / key


def worker(key, source, profile, stage=None, endpoint="/scan", mobile_profile=REFERENCE, depth_noise_profile="legacy"):
    out = (storage(profile) if profile=="1/1" else RUNS) / key
    started=time.monotonic()
    events=[]
    def update(msg):
        JOBS[key] = dict(state="working", message=str(msg),mobile_profile=mobile_profile)
        text=str(msg)
        if not re.search(r"([a-zA-Z]:[\\/]|[/\\]Users[/\\])",text):
            events.append(dict(elapsed_s=round(time.monotonic()-started,3),message=text[:240]))
    try:
        from .runner import digest
        receipt=dict(**depth_fields(depth_noise_profile),key=key,endpoint=endpoint,method="POST",profile=profile,mobile_profile=mobile_profile,
                     resume=stage is not None,upload_bytes=source.stat().st_size,
                     upload_sha256=digest(source),progress=events)
        manifest=ROOT/"files.json"
        if manifest.is_file():
            receipt["source_manifest_sha256"]=digest(manifest)
        isolated_run(source, out, update, profile=profile, stage=stage,mobile_profile=mobile_profile,depth_noise_profile=depth_noise_profile)
        result=read_json(out/"summary.json")
        if result["mobile_profile"]!=mobile_profile or result.get("depth_noise_profile","legacy")!=depth_noise_profile:
            raise ValueError("Unexpected mobile profile in summary")
        receipt["outputs"]={k:v for k,v in result.items() if k.endswith("_sha256")}
        receipt["summary_sha256"]=digest(out/"summary.json")
        with (out/"request.json").open("x",encoding="utf8") as stream:
            json.dump(receipt,stream,indent=2)
        JOBS[key] = dict(state="done", message="Report ready")
    except Exception as error:
        traceback.print_exc()
        JOBS[key] = dict(state="failed", message=str(error)[:500] or type(error).__name__)
    finally:
        try:
            source.unlink(missing_ok=True)
        finally:
            BUSY.release()


class Handler(BaseHTTPRequestHandler):
    def send_response(self,code,message=None):
        self.rejected_post=(self.command=="POST" and code>=400)
        super().send_response(code,message)

    def finish(self):
        # Windows can reset the connection when an early rejection closes
        # over a pending body. Send the response first, then drain at most
        # 64 KiB for 100 ms. Never accept, parse or save a rejected upload.
        if getattr(self,"rejected_post",False):
            import socket
            try:
                self.wfile.flush()
                self.connection.shutdown(socket.SHUT_WR)
                deadline=time.monotonic()+.1
                left=65536
                while left and (remaining:=deadline-time.monotonic())>0:
                    self.connection.settimeout(remaining)
                    block=self.rfile.read1(min(left,8192))
                    if not block:
                        break
                    left-=len(block)
            except OSError:
                pass
        super().finish()

    def log_request(self, code="-", size="-"):
        if code != 200 or "/runs/" not in self.path:
            super().log_request(code, size)

    def headers_for(self, code, mime, size):
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(size))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.end_headers()

    def reply(self, code, data):
        buf = json.dumps(data).encode()
        self.headers_for(code, "application/json", len(buf))
        self.wfile.write(buf)

    def cloud(self,path,checksum):
        total=path.stat().st_size
        etag='"'+checksum+'"'
        start,last=0,total-1
        part=self.headers.get("Range") if self.headers.get("If-Range",etag)==etag else None
        if part is not None:
            match=re.fullmatch(r"bytes=(\d{1,20})-(\d{0,20})",part)
            if match:
                start=int(match[1])
                last=min(last,int(match[2] or last))
            if not match or start>last:
                self.send_response(416)
                self.send_header("Content-Range",f"bytes */{total}")
                self.send_header("Cache-Control","no-store")
                self.end_headers()
                return
        left=last-start+1
        with path.open("rb") as stream:
            try:
                stream.seek(start)
                block=stream.read(min(left,1024*1024))
                if not block:
                    raise OSError("Empty result")
            except OSError:
                return self.reply(409,{"message":"Cloud integrity check failed"})
            self.send_response(206 if part else 200)
            if part:
                self.send_header("Content-Range",f"bytes {start}-{last}/{total}")
            self.send_header("Accept-Ranges","bytes")
            self.send_header("ETag",etag)
            self.send_header("Content-Type","application/octet-stream")
            self.send_header("Content-Disposition",'attachment; filename="'+path.name+'"')
            self.send_header("X-Content-Type-Options","nosniff")
            self.send_header("Cross-Origin-Resource-Policy","same-origin")
            self.send_header("Cache-Control","private, no-store")
            self.send_header("Content-Length",str(left))
            self.end_headers()
            try:
                while block:
                    self.wfile.write(block)
                    left-=len(block)
                    if not left:
                        return
                    block=stream.read(min(left,1024*1024))
            except OSError:
                pass
            # Never send a substitute block. Truncation makes the client fail.
            self.close_connection=True

    def do_GET(self):
        url = urlsplit(self.path).path
        if url == "/guides.json":
            from .scene_layout import stations,name
            from .p40_trial import MODEL,is_trial
            return self.reply(200, dict(guides(),stations=stations(),layout=name(),model=MODEL if is_trial(name()) else "FARO",
                                        mobile_profile=getattr(self.server,"mobile_profile",REFERENCE),
                                        mobile_profiles={k:mobile_settings(k) for k in MOBILE_PROFILES},
                                        depth_noise_profile=getattr(self.server,"depth_noise_profile","legacy"),
                                        envelope=mobile_settings(SAFETY,"d435f-envelope-v1"),
                                        sample_available=AIRCRAFT.is_file()))
        if url in ("/scanner.bin", "/rover.bin", "/p40.bin", "/p40-gst.bin"):
            try:
                data = product(url[1:-4])
            except Exception as error:
                traceback.print_exc()
                return self.reply(503, {"message": str(error)})
            self.headers_for(200, "application/octet-stream", len(data))
            self.wfile.write(data)
            return
        path = STATIC.get(url)
        if match := ALLOWED.fullmatch(url):
            key, name = match.groups()
            folder = folder_for(key)
            path = folder/name
            job = JOBS.get(key)
            active = job and job["state"] == "working"
            done = job["state"] == "done" if job else (folder/"summary.json").is_file()
            if done and name=="merged.ply":
                try:
                    path=split.output(folder,name)
                    if path.is_file() and "merged_sha256" in (report:=read_json(folder/"summary.json")):
                        return self.cloud(path,report["merged_sha256"])
                except (OSError,ValueError):
                    return self.reply(404, {"message":"File unavailable"})
            if done and name in ("bundle.zip","timing.json"):
                from . import export_run
                if name=="timing.json":
                    return self.reply(200,export_run.timing(folder))
                try:
                    files=export_run.entries(folder)
                except (OSError,ValueError,KeyError) as e:
                    return self.reply(409,{"message":str(e)})
                self.send_response(200)
                self.send_header("Content-Type","application/zip")
                self.send_header("Content-Disposition",f'attachment; filename="scan-{key}.zip"')
                self.send_header("Cache-Control","no-store")
                self.send_header("X-Content-Type-Options","nosniff")
                self.send_header("Cross-Origin-Resource-Policy","same-origin")
                self.send_header("Connection","close")
                self.end_headers()
                try:
                    export_run.stream(self.wfile,folder,files)
                except (BrokenPipeError,ConnectionResetError,ConnectionAbortedError):
                    pass
                return
            staged = not done and not job and (folder/"fixed-stage.json").is_file()
            if staged and name == "status.json":
                return self.reply(200, dict(state="staged",message="Fixed acquisition complete. Rover has not started."))
            if staged and name in (*fixed_files("1/1",range(1,21)),"fixed-stage.json","display.bin","physics-seating.json"):
                pass
            elif name == "status.json":
                if job:
                    status = dict(job)
                    if active and status["message"].startswith("{"):
                        status["message"]="Verifying outputs"
                    if active:
                        for field, file in (("camera","camera/latest.json"),("route","live.json")):
                            try:
                                status[field] = read_json(folder/file)
                            except (OSError, ValueError):
                                pass  # An atomic publication may still be pending on Windows.
                        status["tracking"] = (folder/"proposal.json").is_file()
                        status["camera_closed"] = (folder/"camera/index.json").is_file()
                    return self.reply(200, status)
                if done:
                    return self.reply(200, dict(state="done", message="Saved run"))
                path = None
            elif not done and not (active and (name.startswith("camera/") or name in
                                    ("live.json","display.bin","run.json","proposal.json"))):
                path = None
        if not path or not path.is_file():
            return self.reply(404, {"message": "File unavailable"})
        mime = {".js":"text/javascript", ".css":"text/css", ".html":"text/html; charset=utf-8",
                ".json":"application/json",".jpg":"image/jpeg"}.get(path.suffix, "application/octet-stream")
        if path.name in ("latest.jpg","latest.json","live.json"):
            data = path.read_bytes()
            self.headers_for(200, mime, len(data))
            self.wfile.write(data)
            return
        with path.open("rb") as stream:
            self.headers_for(200, mime, path.stat().st_size)
            shutil.copyfileobj(stream, self.wfile)

    def do_POST(self):
        if self.path not in ("/scan","/sample"):
            return self.reply(404, {"message":"Unknown endpoint"})
        if self.path == "/sample" and not AIRCRAFT.is_file():
            return self.reply(404, {"message":"Supply the optional 787 sample locally or upload an STL."})
        origin = self.headers.get("Origin")
        profile = self.headers.get("X-Profile", "1/1")
        mobile_profile=self.headers.get("X-Mobile-Profile",getattr(self.server,"mobile_profile",REFERENCE))
        choice=self.headers.get("X-Depth-Noise-Profile",getattr(self.server,"depth_noise_profile","legacy"))
        try:
            mobile_settings(mobile_profile,choice)
            if choice!="legacy" and profile!="1/1":
                raise ValueError("Full native acquisition required")
        except ValueError as exc:
            return self.reply(400,{"message":str(exc)})
        if mobile_profile not in MOBILE_PROFILES:
            return self.reply(400,{"message":"Unknown mobile profile"})
        if profile not in PROFILES:
            return self.reply(400, {"message":"Choose an available profile"})
        port = self.server.server_port
        if self.headers.get("Host") not in (f"127.0.0.1:{port}", f"localhost:{port}") or (
                origin and origin != "http://" + self.headers.get("Host")):
            return self.reply(403, {"message":"Local uploads only"})
        try:
            size = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            size = -1
        if self.headers.get_content_type() != "application/octet-stream" or not (
            (self.path == "/scan" and 0 < size <= MAX_UPLOAD) or (self.path == "/sample" and size == 0)
        ):
            return self.reply(413, {"message":"Upload an STL of at most 32 MiB"})
        stage_key = self.headers.get("X-Fixed-Stage")
        if stage_key is not None and not re.fullmatch("[a-f0-9]{24}", stage_key):
            return self.reply(400, {"message":"Invalid stage ID"})
        stage = folder_for(stage_key) if stage_key else None
        try:
            source_root=storage(profile)
            if profile=="1/1":
                from .runner import local_cache
                source_root=local_cache()
        except OSError as e:
            return self.reply(400,{"message":str(e)})
        if not BUSY.acquire(False):
            return self.reply(409, {"message":"Another run is active. Try again when it finishes."})
        key = secrets.token_hex(12)
        source = source_root / (key + ".stl")
        try:
            RUNS.mkdir(exist_ok=True)
            if stage:
                if not (stage/"fixed-stage.json").is_file():
                    raise ValueError("Fixed stage unavailable")
                reserve=640*1024**2+(size or AIRCRAFT.stat().st_size)
                if profile=="1/1":
                    from .native_stream import drive_guard
                    drive_guard(stage,(stage/"scan.ply").stat().st_size,reserve)
                if shutil.disk_usage(stage.resolve()).free < reserve:
                    raise OSError("Insufficient disk reserve to resume")
            else:
                if choice!="legacy" and split.configured():
                    from .service_jobs import storage_ready
                    if not storage_ready(storage(profile)):
                        raise OSError("Native admission needs additional disk or memory headroom")
                check_space(storage(profile) if profile=="1/1" else RUNS, profile, size or AIRCRAFT.stat().st_size)
            if profile=="1/1" and shutil.disk_usage(source.parent).free < 384*1024**2+MAX_UPLOAD:
                raise OSError("Need local headroom for temporary STL upload")
            self.connection.settimeout(30)
            with source.open("xb") as target:
                if self.path == "/sample":
                    with AIRCRAFT.open("rb") as aircraft:
                        shutil.copyfileobj(aircraft, target)
                while size:
                    block = self.rfile.read(min(256 * 1024, size))
                    if not block:
                        raise ValueError("Interrupted upload")
                    target.write(block)
                    size -= len(block)
            check_source(source)
            if stage:
                if (read_json(stage/"run.json").get("mobile_profile",REFERENCE)!=mobile_profile or
                    read_json(stage/"run.json").get("depth_noise_profile","legacy")!=choice):
                    raise ValueError("Select the profile recorded in this fixed stage")
                # Large manifests are hashed once, by the fresh worker. Keep the HTTP request short.
                if profile!="1/1":
                    validate_stage(source,stage,profile)
                elif read_json(stage/"fixed-stage.json")["profile"]!=profile:
                    raise ValueError("Wrong staged profile")
            JOBS[key] = dict(state="working", mobile_profile=mobile_profile, message="Resuming from verified measurements" if stage else "Starting MuJoCo")
            threading.Thread(target=worker, args=(key, source, profile, stage, self.path,mobile_profile,choice)).start()
        except Exception as error:
            BUSY.release()
            source.unlink(missing_ok=True)
            return self.reply(400, {"message":str(error)})
        self.reply(202, {"key":key})


def serve(port=5186,mobile_profile=REFERENCE,depth_noise_profile="legacy"):
    if not STATIC["/three.module.js"].is_file():
        raise SystemExit("Run npm.cmd ci in the project root first.")
    with ThreadingHTTPServer(("127.0.0.1", port), Handler) as server:
        server.mobile_profile=mobile_profile
        server.depth_noise_profile=depth_noise_profile
        print(f"Hangar Scan Lab   http://127.0.0.1:{server.server_port}/", flush=True)
        server.serve_forever()

