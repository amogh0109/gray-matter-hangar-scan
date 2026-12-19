"""Private background service, loopback backend only. See portable/DEPLOYMENT.md."""
import argparse
import base64
import hashlib
import hmac
from http.cookies import SimpleCookie
from http.server import ThreadingHTTPServer
import os
from . import split_storage as split
import re
import threading
import time
from urllib.parse import urlsplit

from . import web,runner,service_jobs as jobs

ROOT=split.primary(runner.RUNS)/"private-v1"
PUBLIC=frozenset(web.STATIC)|{"/guides.json","/rover.bin","/p40-gst.bin","/p40.bin"}
ALLOWED=re.compile(r"/runs/([0-9a-f]{24})/((?:run|status|summary|mobile|live|proposal|request|instrument|"
                   r"safety-sensors|energy|mission|fusion|timing|physics-seating|mobile-physics-seating)\.json|"
                   r"(?:mobile|scan|merged)\.ply|(?:display|mobile)\.bin|"
                   rf"camera/(?:latest\.jpg|latest\.json|index\.json|{runner.FRAME_NAME}))")
HANDLE=re.compile(r"([a-f0-9]{24})\.([A-Za-z0-9_-]{43})")
POOL=threading.BoundedSemaphore(16)
BULK=threading.BoundedSemaphore(2)
HTML=(runner.HERE/"index.html").read_bytes()
MAP=re.search(rb'<script type="importmap">(.*?)</script>',HTML,re.S)[1]
MAP_HASH=base64.b64encode(hashlib.sha256(MAP).digest()).decode()


def authority(origin):
    parsed=urlsplit(origin)
    if (parsed.scheme!="https" or not parsed.hostname or parsed.netloc!=parsed.hostname or
        parsed.path or parsed.query or parsed.fragment or
        not re.fullmatch(r"[a-z0-9][a-z0-9.-]{1,200}[a-z0-9]",parsed.hostname)):
        raise ValueError("Expected a single HTTPS origin with no path or port")
    return parsed.netloc


def access(directory,token):
    if not re.fullmatch(r"[A-Za-z0-9_-]{43}",token):
        return None
    try:
        meta=jobs.get_state(directory)
    except (ValueError,OSError):
        return None
    if not hmac.compare_digest(meta["token_sha256"],jobs.token_hash(token)) or time.time()>=meta["expires"]:
        return None
    return meta


class Listener(ThreadingHTTPServer):
    """One manager per storage root. No out-of-process network listeners."""
    allow_reuse_address=False
    request_queue_size=32
    daemon_threads=True

    def __init__(self,root,port,origin=None,depth_noise_profile="legacy"):
        self.depth_noise_profile=depth_noise_profile
        runner.mobile_settings(runner.SAFETY,depth_noise_profile)
        self.root=root
        self.admission=threading.Lock()
        self.host=authority(origin) if origin else None
        self.child=None
        self.uploads=[]
        self.mobile_profile=runner.SAFETY
        super().__init__(("127.0.0.1",port),Handler)
        if not self.host:
            self.host="127.0.0.1:"+str(self.server_port)
        self.origin=origin or "http://"+self.host

    def results(self,directory):
        return directory/"result"

    def process_request(self,request,address):
        request.settimeout(30)
        if not POOL.acquire(False):
            self.shutdown_request(request)
            return
        try:
            super().process_request(request,address)
        except Exception:
            POOL.release()
            raise

    def process_request_thread(self,request,address):
        try:
            super().process_request_thread(request,address)
        finally:
            POOL.release()

    def handle_error(self,request,client_address):
        # Deliberately exclude request lines, links, bearer cookies and client IPs.
        print("Request aborted",flush=True)

    def schedule(self):
        if self.child and self.child.poll() is None:
            return
        if any(jobs.get_state(p.parent)["state"] in jobs.ACTIVE for p in self.root.glob("*/job.json")):
            try:
                with jobs.exclusive(self.root/"gpu.lock"):
                    pass
            except OSError:
                return
            self.child=jobs.dispatch(self.root)

    def service_actions(self):
        if self.admission.acquire(False):
            try:
                self.schedule()
            finally:
                self.admission.release()


class Handler(web.Handler):
    server_version="ScanLab"
    sys_version=""

    def log_message(self,*args):
        pass

    def log_request(self,*args):
        pass

    def end_headers(self):
        self.send_header("Referrer-Policy","no-referrer")
        self.send_header("X-Frame-Options","DENY")
        self.send_header("Content-Security-Policy",f"default-src 'self'; script-src 'self' 'sha256-{MAP_HASH}'; "
                         "connect-src 'self'; img-src 'self' data: blob:; style-src 'self' 'unsafe-inline'; "
                         "object-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
        super().end_headers()

    def permitted(self):
        return (self.headers.get_all("Host")==[self.server.host] and self.path.startswith("/") and
                self.headers.get_all("Origin",[]) in ([],[self.server.origin]) and
                (self.headers.get("Sec-Fetch-Site","none") in ("none","same-origin") or
                 (self.command=="GET" and self.path.split("?")[0]=="/" and
                  self.headers.get("Sec-Fetch-Mode")=="navigate")) and
                not self.headers.get_all("Transfer-Encoding"))

    def do_POST(self):
        if (not self.permitted() or self.headers.get("Origin")!=self.server.origin or
            self.headers.get("X-Scan-Lab")!="1"):
            return self.reply(403,{"message":"Invalid request origin"})
        sizes=self.headers.get_all("Content-Length",[])
        if len(sizes)!=1 or not re.fullmatch(r"[0-9]{1,9}",sizes[0]):
            return self.reply(400,{"message":"One explicit content length is required"})
        size=int(sizes[0])
        if self.path=="/access":
            if size==68:
                match=HANDLE.fullmatch(self.rfile.read(size).decode("ascii","replace"))
                if match:
                    key,token=match.groups()
                    meta=access(self.server.root/key,token)
                    if meta:
                        secure="; Secure" if self.server.origin.startswith("https:") else ""
                        self.send_response(204)
                        self.send_header("Set-Cookie",f"scan_{key}={token}; Path=/runs/{key}/; "
                                         f"HttpOnly; SameSite=Strict; Max-Age={max(1,int(meta['expires']-time.time()))}{secure}")
                        self.send_header("Cache-Control","no-store")
                        self.send_header("Content-Length","0")
                        self.end_headers()
                        return
            return self.reply(404,{"message":"Result link unavailable or expired"})
        if self.path!="/scan":
            return self.reply(404,{"message":"Unknown endpoint"})
        if (self.headers.get_all("X-Profile",["1/1"])!=["1/1"] or
            self.headers.get_all("X-Mobile-Profile",[runner.SAFETY])!=[runner.SAFETY] or
            self.headers.get_all("X-Depth-Noise-Profile",[self.server.depth_noise_profile])!=[self.server.depth_noise_profile] or
            self.headers.get_all("X-Fixed-Stage")):
            return self.reply(400,{"message":"Fresh native Safety runs only"})
        if (not 15<size<=runner.MAX_UPLOAD or self.headers.get_content_type()!="application/octet-stream"
            or self.headers.get("Content-Encoding","identity")!="identity"):
            return self.reply(413,{"message":"One uncompressed STL up to 32 MiB"})
        if not self.server.admission.acquire(timeout=.15):
            return self.defer("busy")
        try:
            t=time.monotonic()
            self.server.uploads=[x for x in self.server.uploads if t-x<60]
            if len(self.server.uploads)>=6:
                return self.defer("busy")
            self.server.uploads.append(t)
            state=jobs.capacity(self.server.root)
            if state!="ready":
                return self.defer(state)
            body=self.rfile.read(size)
            if len(body)!=size:
                raise ValueError("Incomplete upload")
            key,token=jobs.admit(self.server.root,body,self.server.depth_noise_profile)
            self.reply(202,{"key":key,"handle":key+"."+token,"valid_hours":jobs.LIFETIME//3600})
        except ValueError:
            self.reply(400,{"message":"Invalid STL or incomplete upload"})
        except OSError:
            self.defer("capacity")
        finally:
            self.server.admission.release()

    def defer(self,state):
        msg="GPU occupied. Try again later." if state=="busy" else "Insufficient worker headroom. Upload declined."
        self.send_response(429 if state=="busy" else 503)
        self.send_header("Retry-After","60")
        self.send_header("Cache-Control","no-store")
        self.send_header("Content-Type","application/json")
        self.end_headers()
        self.wfile.write(web.json.dumps({"message":msg}).encode())

    def do_GET(self):
        if not self.permitted():
            return self.reply(403,{"message":"Request refused"})
        url=urlsplit(self.path).path
        if url=="/healthz":
            return self.reply(200,{"state":"online"})
        if url=="/readyz":
            state=jobs.capacity(self.server.root)
            return self.reply(200 if state=="ready" else 503,{"state":state})
        if url=="/guides.json":
            from .scene_layout import stations,name
            from .p40_trial import MODEL
            return self.reply(200,dict(web.guides(),layout=name(),stations=stations(),model=MODEL,
                                       private=True,mobile_profile=runner.SAFETY,sample_available=False,
                                       depth_noise_profile=self.server.depth_noise_profile,
                                       envelope=runner.mobile_settings(runner.SAFETY,"d435f-envelope-v1")))
        if url=="/":
            page=HTML.replace(b'<body>',b'<body data-private>').replace(
                b'Local development',b'Private background jobs').replace(
                b'<button id="sample"',b'<button hidden id="sample"')
            self.headers_for(200,"text/html; charset=utf-8",len(page))
            self.wfile.write(page)
            return
        if url in PUBLIC:
            return super().do_GET()
        match=ALLOWED.fullmatch(url)
        if not match:
            return self.reply(404,{"message":"File unavailable"})
        key,name=match.groups()
        cookie=SimpleCookie(self.headers.get("Cookie",""))
        value=cookie.get("scan_"+key)
        directory=self.server.root/key
        meta=access(directory,value.value) if value else None
        if meta is None:
            return self.reply(404,{"message":"File unavailable"})
        out=self.server.results(directory)
        done=meta["state"]=="done"
        active=meta["state"] in jobs.ACTIVE
        if name=="status.json":
            payload=dict(state="working" if active else meta["state"],message=meta["message"],
                         mobile_profile=runner.SAFETY,expires=meta["expires"])
            if active:
                for k,src in (("camera","camera/latest.json"),("route","live.json")):
                    try:
                        payload[k]=runner.read_json(out/src)
                    except (OSError,ValueError):
                        pass
                payload["tracking"]=(out/"proposal.json").is_file()
                payload["camera_closed"]=(out/"camera/index.json").is_file()
            return self.reply(200,payload)
        if not done and not (active and (name in ("display.bin","run.json","proposal.json","live.json")
                                           or name.startswith("camera/"))):
            return self.reply(404,{"message":"File unavailable"})
        if name=="timing.json":
            from .export_run import timing
            return self.reply(200,timing(out))
        try:
            path=split.output(out,name)
        except (ValueError,OSError):
            return self.reply(404,{"message":"File unavailable"})
        external=name=="merged.ply" and split.enabled(out)
        if not path.is_file() or path.is_symlink() or not (external or path.resolve().is_relative_to(out.resolve())):
            return self.reply(404,{"message":"File unavailable"})
        if path.suffix==".ply":
            if not BULK.acquire(False):
                return self.defer("busy")
            try:
                self.cloud(path,runner.read_json(out/"summary.json")[
                    {"scan":"fixed","mobile":"mobile","merged":"merged"}[path.stem]+"_sha256"])
            finally:
                BULK.release()
            return
        data=path.read_bytes()
        self.headers_for(200,{".jpg":"image/jpeg",".json":"application/json"}.get(
                         path.suffix,"application/octet-stream"),len(data))
        self.wfile.write(data)


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--depth-noise-profile",choices=runner.DEPTH_PROFILES,default="legacy")
    cli.add_argument("--port",type=int,default=5188)
    cli.add_argument("--origin",help="Exact HTTPS origin behind an authorized local proxy")
    cli.add_argument("--worker",action="store_true")
    args=cli.parse_args()
    os.environ["GRAYMATTER_LAYOUT"]=jobs.LAYOUT
    ROOT.mkdir(parents=True,exist_ok=True)
    if args.worker:
        return jobs.work_once(ROOT)
    from .portable.bootstrap import verify,sha,HANGAR
    verify()
    from .mission_report import powered_trial
    with powered_trial(args.depth_noise_profile):
        runner.energy_preflight()
    if sha(runner.HANGAR)!=HANGAR:
        raise SystemExit("Provision the registered hangar first")
    from .native_sensor import wp, DEVICE
    if not wp.get_device(DEVICE).is_cuda:
        raise SystemExit("CUDA device required")
    with jobs.exclusive(ROOT/"listener.lock"), Listener(ROOT,args.port,args.origin,args.depth_noise_profile) as http:
        print("Private loopback worker",http.server_port,"admission",jobs.capacity(ROOT),flush=True)
        http.serve_forever(poll_interval=1)


if __name__=="__main__":
    main()
