"""Judge delivery adapter. Runs the existing R11 fresh simulation, never historical data."""

import argparse
import html
import http.client
import json
import os
import queue
import re
import secrets
import shutil
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit


MAX_UPLOAD = 96 * 1024 * 1024
MIN_FREE = 40 * 1024**3
ID = re.compile(r"[0-9a-f]{32}")
VIEW_ENDPOINT = re.compile(r"(?P<quote>['\"])/(?P<route>three\.module\.js|three\.core\.js|OrbitControls\.js|r08\.js|status|new|model|gst|power|depth/|mission-result\.json|motion\.json|fusion\.json|mobile-energy\.json|summary\.json|assessment\.json|merged\.ply|mobile\.ply|scan\.ply)")


def save(path, data):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(data, indent=2), encoding="utf-8")
    temp.replace(path)


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


class Delivery:
    def __init__(self, project, data, token):
        self.project = project
        self.data = data
        self.token = token
        self.prefix = f"/judge/{token}/"
        self.pending = queue.Queue()
        self.viewers = {}
        self.lock = threading.Lock()
        for path in sorted(data.glob("*.state.json")):
            record = load(path)
            if record["status"] == "queued":
                self.pending.put(record["id"])
            elif record["status"] == "running":
                record.update(status="interrupted", message="Server restarted during acquisition. Please submit a new job.")
                save(path, record)
        threading.Thread(target=self.run_jobs, daemon=True).start()

    def state(self, job_id):
        if not ID.fullmatch(job_id):
            return None
        path = self.data / f"{job_id}.state.json"
        return load(path) if path.is_file() else None

    def update(self, job_id, **changes):
        path = self.data / f"{job_id}.state.json"
        record = load(path)
        record.update(changes)
        save(path, record)

    def run_jobs(self):
        from rebuild.r10_manual import GPU
        from rebuild.r11_storage import runtime_environment

        while True:
            job_id = self.pending.get()
            job = self.data / job_id
            source = self.data / f"{job_id}.stl"
            log = self.data / f"{job_id}.worker.log"
            self.update(job_id, status="running", message="Fresh native fixed surveys and autonomous rover acquisition are running.")
            try:
                env = runtime_environment(self.data, True)
                env.update(GRAYMATTER_R11_MANUAL="1", GRAYMATTER_R11_UPLOAD="1")
                command = [str(GPU), "-B", "-u", "-m", "submission.hosting.rover_telemetry", "--source", str(source),
                           "--job", str(job), "--output-volume", str(self.data), "--external-only",
                           "--layout", "s04", "--scenario", "nominal", "--surveys", "2", "--windows", "4",
                           "--logical-windows", "96", "--anchors", "4096"]
                with log.open("wb") as stream:
                    worker = subprocess.Popen(command, cwd=self.project, env=env, stdout=stream, stderr=subprocess.STDOUT,
                                              stdin=subprocess.DEVNULL, creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0)
                    code = worker.wait()
                summary = job / "summary.json"
                if code or not summary.is_file():
                    self.update(job_id, status="failed", message="Simulation stopped without a sealed merged point cloud. See worker log.")
                else:
                    self.update(job_id, status="complete", message="Sealed merged point cloud available.")
            except Exception as exc:
                self.update(job_id, status="failed", message=f"Simulation could not finish: {type(exc).__name__}")
            finally:
                self.pending.task_done()

    def viewer(self, job_id):
        from rebuild.r10_web import Service

        with self.lock:
            if job_id not in self.viewers:
                class QuietService(Service):
                    pass
                server = ThreadingHTTPServer(("127.0.0.1", 0), QuietService)
                server.out = self.data / job_id
                server.cache = None
                server.allow_upload = False
                server.powered_config = None
                server.gate = threading.Lock()
                server.note = "Sealed fresh R11 powered engineering simulation"
                threading.Thread(target=server.serve_forever, daemon=True).start()
                self.viewers[job_id] = server
            return self.viewers[job_id].server_port


HOME = """<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Gray Matter Hangar Scan</title><style>
*{box-sizing:border-box}body{margin:0;background:#071822;color:#e5f2f6;font:16px/1.5 system-ui,sans-serif}main{max-width:760px;margin:64px auto;padding:26px}section{background:#102732;border:1px solid #2c4752;padding:24px;border-radius:14px;margin:20px 0}h1{font-size:2.2rem;line-height:1.1;margin:0 0 12px}h2{font-size:1.25rem}small,p{color:#bfd1d8}a{color:#91ded6}button{background:#8be1cf;color:#05212b;border:0;border-radius:8px;padding:12px 18px;font-weight:700;cursor:pointer}input{color:#dcebf0;margin:12px 0;max-width:100%}button[disabled]{opacity:.5}code{overflow-wrap:anywhere}#message{white-space:pre-wrap}</style><main><h1>Gray Matter Hangar Scan</h1><p>Fresh powered S04 engineering simulation · 15 Leica P40 scanners · Robotnik RB-KAIROS+ / UR12e / Zivid MR130</p><section><h2>Upload a test object</h2><p>Upload an STL in metres, Z up, up to 96 MiB. A background job runs the existing R11 native MuJoCo simulation, then returns its sealed merged PLY and replay. Save your unique job link. Multiple submissions are processed in order.</p><input id="file" type="file" accept=".stl"><br><button id="send">Start autonomous scan</button><p id="message" role="status"></p></section><section><h2>Submission documentation</h2><p><a href="https://github.com/amogh0109/gray-matter-hangar-scan">Source repository</a> · <a href="https://github.com/amogh0109/gray-matter-hangar-scan/blob/main/submission/Gray-Matter-BOM.pdf">BOM and architecture</a></p><p><small>The final R15 staged experiment is separately documented in the repository. This upload interface runs the existing fresh R11 powered engineering pipeline. It does not reuse staged scans or claim a fresh R15 result.</small></p></section></main><script>document.getElementById('send').onclick=async()=>{const f=document.getElementById('file').files[0],b=document.getElementById('send'),m=document.getElementById('message');if(!f){m.textContent='Choose an STL file first.';return}b.disabled=true;m.textContent='Uploading…';try{const r=await fetch('new',{method:'POST',body:f});const d=await r.json();if(!r.ok)throw Error(d.message);location.href=d.url}catch(e){m.textContent=e.message;b.disabled=false}}</script></html>"""

JOB = """<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Scan job</title><style>body{margin:50px auto;max-width:760px;background:#071822;color:#e5f2f6;font:16px/1.6 system-ui;padding:20px}a{color:#91ded6}section{background:#102732;padding:22px;border-radius:12px}pre{white-space:pre-wrap;overflow-wrap:anywhere;font-size:13px}#results{display:none}</style><h1>Autonomous scan job</h1><p><a id="stable" href="#">Save your durable job link</a> to return even if the tunnel reconnects.</p><section><h2 id="state">Loading</h2><p id="message" role="status"></p><pre id="progress"></pre><div id="results"><p><a href="view/">Open 3D replay</a> · <a href="view/merged.ply">Download merged PLY</a> · <a href="view/summary.json">Completion report</a> · <a href="view/motion.json">Motion and collision log</a></p></div><p><a href="worker.log">Worker log</a></p></section><p><a href="../../">Upload another STL</a></p><script>const path=location.pathname.split('/');document.getElementById('stable').href='https://amogh0109.github.io/gray-matter-hangar-scan/#'+path[2]+'/job/'+path[4];async function refresh(){try{let r=await fetch('status'),d=await r.json();document.getElementById('state').textContent=d.status;document.getElementById('message').textContent=d.message;document.getElementById('progress').textContent=d.progress||'';if(d.status==='complete')document.getElementById('results').style.display='block';if(['queued','running'].includes(d.status))setTimeout(refresh,5000)}catch(e){setTimeout(refresh,5000)}}refresh()</script></html>"""


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *_):
        pass

    def send(self, code, body, kind="application/json"):
        if isinstance(body, dict):
            body = json.dumps(body).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(body)

    def route(self):
        path = urlsplit(self.path).path
        delivery = self.server.delivery
        if path.startswith(delivery.prefix):
            return path[len(delivery.prefix):]
        return None

    def do_POST(self):
        delivery = self.server.delivery
        if self.route() != "new":
            return self.send(404, {"message": "Not found"})
        length = self.headers.get("Content-Length", "")
        if not length.isdecimal() or len(length) > 10 or not 84 <= int(length) <= MAX_UPLOAD or self.headers.get("Transfer-Encoding"):
            self.close_connection = True
            return self.send(413, {"message": "STL must be between 84 bytes and 96 MiB."})
        if shutil.disk_usage(delivery.data).free < MIN_FREE or delivery.pending.qsize() >= 5:
            self.close_connection = True
            return self.send(503, {"message": "Capacity is temporarily unavailable. Please retry."})
        job_id = secrets.token_hex(16)
        source = delivery.data / f"{job_id}.stl"
        self.connection.settimeout(120)
        try:
            with source.open("xb") as stream:
                remaining = int(length)
                while remaining:
                    chunk = self.rfile.read(min(remaining, 1024 * 1024))
                    if not chunk:
                        raise ValueError("Incomplete upload")
                    stream.write(chunk)
                    remaining -= len(chunk)
            save(delivery.data / f"{job_id}.state.json", {"id": job_id, "status": "queued", "message": "Waiting for the simulation worker."})
            delivery.pending.put(job_id)
            return self.send(202, {"url": f"job/{job_id}/"})
        except (OSError, ValueError):
            self.close_connection = True
            return self.send(400, {"message": "Upload was incomplete. Please retry."})

    def do_GET(self):
        delivery = self.server.delivery
        path = self.route()
        if path == "":
            return self.send(200, HOME, "text/html; charset=utf-8")
        if path == "health":
            return self.send(200, {"ready": True, "queue": delivery.pending.qsize(), "profile": "fresh R11 powered S04"})
        if path is None or not (match := re.fullmatch(r"job/([0-9a-f]{32})/(.*)", path)):
            return self.send(404, {"message": "Not found"})
        job_id, tail = match.groups()
        record = delivery.state(job_id)
        if record is None:
            return self.send(404, {"message": "Not found"})
        log = delivery.data / f"{job_id}.worker.log"
        if tail == "":
            return self.send(200, JOB, "text/html; charset=utf-8")
        if tail in ("status", "worker.log"):
            progress = ""
            if log.is_file():
                with log.open("rb") as stream:
                    stream.seek(max(0, log.stat().st_size - 16000))
                    progress = stream.read().decode("utf-8", errors="replace")
            if tail == "worker.log":
                return self.send(200, progress, "text/plain; charset=utf-8")
            # Return only status, never filesystem paths or launch arguments.
            return self.send(200, {"status": record["status"], "message": record["message"], "progress": progress})
        if tail.startswith("view/") and record["status"] == "complete":
            return self.proxy(job_id, tail[5:])
        return self.send(404, {"message": "No completed output is available."})

    def proxy(self, job_id, tail):
        delivery = self.server.delivery
        if tail and not re.fullmatch(r"(?:[a-zA-Z0-9_.-]+|depth/[0-9]{1,5})", tail):
            return self.send(404, {"message": "Not found"})
        port = delivery.viewer(job_id)
        connection = http.client.HTTPConnection("127.0.0.1", port, timeout=180)
        headers = {"Host": f"127.0.0.1:{port}", "Sec-Fetch-Site": "none"}
        for key in ("Range", "If-Range"):
            if self.headers.get(key):
                headers[key] = self.headers[key]
        try:
            connection.request("GET", "/" + tail, headers=headers)
            response = connection.getresponse()
            kind = response.getheader("Content-Type", "application/octet-stream")
            if tail in ("", "r08.js"):
                prefix = delivery.prefix + f"job/{job_id}/view/"
                data = response.read().decode("utf-8")
                data = VIEW_ENDPOINT.sub(lambda m: m.group("quote") + prefix + m.group("route"), data)
                return self.send(response.status, data, kind)
            self.send_response(response.status)
            for key in ("Content-Type", "Content-Length", "Content-Disposition", "Content-Range", "Accept-Ranges", "ETag"):
                value = response.getheader(key)
                if value is not None:
                    self.send_header(key, value)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Referrer-Policy", "no-referrer")
            self.end_headers()
            while chunk := response.read(1024 * 1024):
                self.wfile.write(chunk)
        except (OSError, http.client.HTTPException):
            self.close_connection = True
        finally:
            connection.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project", required=True, type=Path)
    parser.add_argument("--data", required=True, type=Path)
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    project = args.project.resolve(strict=True)
    data = args.data.resolve(strict=True)
    sys.path.insert(0, str(project))
    os.chdir(project)
    token_path = data / "access.json"
    if not token_path.exists():
        save(token_path, {"token": secrets.token_urlsafe(32)})
    token = load(token_path)["token"]
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.delivery = Delivery(project, data, token)
        print(f"Judge gateway ready on loopback port {args.port}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()

