"""Interactive presentation proxy for the already-running judge acquisition service.

The existing judge_gateway owns uploads, workers, and result artifacts. This
process reads completed measurement records for display only and can be
restarted without stopping a simulation.
"""
import argparse
import http.client
import json
import os
import queue
import re
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit, parse_qs

import numpy as np

ID = re.compile(r"[a-f0-9]{32}")
STATIONS = (1, 3, 4, 5, 6, 7, 8, 9, 11, 12, 13, 14, 15, 16, 17)
FRONTEND = Path(__file__).parent / "dashboard"


def read(path):
    try:
        return json.loads(path.read_bytes())
    except (OSError, ValueError):
        return None


class VisualState:
    def __init__(self, project, data, token):
        self.project, self.data = project, data
        self.prefix = f"/judge/{token}/"
        config = read(project / "research/industrial/release09/fixed-view-candidates.json")
        variant = next(v for v in config["variants"] if v["name"] == "R09-preinstall-option-1")
        self.stations = variant["stations"]
        self.samples = {}
        self.requests = queue.Queue()
        self.pending = set()
        self.lock = threading.Lock()
        from rover_display import RoverDisplay
        self.rover = RoverDisplay()
        from best_detail import ArchiveDetail
        self.best_detail = ArchiveDetail(data.parent / "best-detail-index")
        self.full_downloads = threading.BoundedSemaphore(2)
        threading.Thread(target=self.sample_loop, daemon=True).start()

    def state(self, job_id):
        if not ID.fullmatch(job_id):
            return None
        return read(self.data / f"{job_id}.state.json")

    def stations_for(self, job_id):
        job = self.data / job_id
        records = []
        for pass_no in (0, 1):
            for sid in STATIONS:
                record = read(job / f"pass{pass_no}" / f"S{sid:02}.json")
                if record and record.get("id") == sid and record.get("points", 0) >= 0 and record.get("raw_sha256"):
                    records.append((pass_no, sid, record))
        return records

    def status(self, job_id):
        record = self.state(job_id)
        if record is None:
            return None
        job = self.data / job_id
        records = self.stations_for(job_id)
        captured = [{"pass": p, "id": sid, "points": rec["points"], "xyz": rec["xyz"],
                     "fit_accepted": rec.get("fit", {}).get("accepted"), "key": f"{p}-{sid}-{rec['raw_sha256'][:12]}"}
                    for p, sid, rec in records]
        progress_lines = []
        progress = job / "progress.log"
        try:
            with progress.open("rb") as stream:
                stream.seek(max(0, progress.stat().st_size - 9000))
                progress_lines = stream.read().decode("utf-8", "replace").splitlines()[-16:]
        except OSError:
            pass
        mission = read(job / "motion/mission-result.json")
        summary = read(job / "summary.json")
        if record["status"] == "queued":
            phase = "queued"
        elif record["status"] == "complete" and summary:
            phase = "complete"
        elif record["status"] in ("failed", "interrupted"):
            phase = "stopped"
        elif (job / "motion").is_dir():
            phase = "rover"
        elif any(job.glob("detail-*")) or any(job.glob("survey-*")):
            phase = "adaptive"
        elif (job / "pass1").is_dir():
            phase = "survey2"
        elif (job / "pass0").is_dir():
            phase = "survey1"
        else:
            phase = "preparing"
        follow_up = None
        if phase == "adaptive":
            for line in reversed(progress_lines):
                if match := re.search(r"R11 native confirmed anchors (\d+)/(\d+); candidates (\d+)",line):
                    follow_up = {"checked": int(match[1]), "total": int(match[2])}
                    break
        return {"status": record["status"], "message": record["message"], "phase": phase,
                "stations": self.stations, "captures": captured, "native_rows": sum(c["points"] for c in captured),
                "recent": progress_lines, "follow_up": follow_up,
                "summary": {k: summary[k] for k in ("points", "merged_bytes", "merged_sha256") if k in summary} if summary else None,
                "motion_events": mission.get("motion_events") if mission else None,
                "sample_mode": "display-only native measurement subset"}

    def sample(self, job_id, pass_no, sid):
        if self.state(job_id) is None or pass_no not in (0, 1) or sid not in STATIONS:
            return None, False
        path = self.data / job_id / f"pass{pass_no}" / f"S{sid:02}.json"
        record = read(path)
        if not record or not record.get("raw_sha256"):
            return None, False
        key = (job_id, pass_no, sid, record["raw_sha256"])
        with self.lock:
            if key in self.samples:
                return self.samples[key], True
            if key not in self.pending:
                self.pending.add(key)
                self.requests.put((key, path.parent, record))
        return None, True

    def sample_loop(self):
        from rebuild.r08_compact import _projection
        from rebuild.r10_native_store import Records

        while True:
            key, stage, record = self.requests.get()
            try:
                if not record["points"]:
                    data = b""
                else:
                    data = self.project_sample(stage, record, Records, _projection)
                with self.lock:
                    self.samples[key] = data
            except (OSError, ValueError, KeyError, RuntimeError):
                # A file can be in the process of closing. Future requests retry.
                pass
            finally:
                with self.lock:
                    self.pending.discard(key)
                self.requests.task_done()

    @staticmethod
    def project_sample(stage, record, Records, projection):
        """A bounded subset of sealed, hash-checked native rows, never STL points."""
        emit = projection(stage, record)
        with Records(record) as native:
            if native.compact:
                blocks = np.unique(np.linspace(0, len(native.blocks) - 1, min(len(native.blocks), 12), dtype=int))
                parts = []
                for index in blocks:
                    block = native.block(int(index))
                    pick = np.linspace(0, len(block) - 1, min(256, len(block)), dtype=int)
                    parts.append(emit(block[pick]))
                points = np.concatenate(parts, axis=0)
            else:
                picks = np.linspace(0, native.n - 1, min(3072, native.n), dtype=np.int64)
                points = emit(native.take(picks))
        return np.ascontiguousarray(points, dtype="<f4").tobytes()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *_):
        pass

    def send(self, status, body, content_type="application/json"):
        if isinstance(body, dict):
            body = json.dumps(body).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(body)

    def route(self):
        path = urlsplit(self.path).path
        prefix = self.server.visual.prefix
        return path[len(prefix):] if path.startswith(prefix) else None

    def do_POST(self):
        if self.route() != "new":
            self.close_connection = True
            return self.send(404, {"message": "Not found"})
        length = self.headers.get("Content-Length", "")
        if not length.isdecimal() or len(length) > 10 or not 84 <= int(length) <= 96 * 1024 * 1024:
            self.close_connection = True
            return self.send(413, {"message": "STL must be between 84 bytes and 96 MiB."})
        data = self.server.visual.data
        gate = data / "backend-upgrade.lock"
        inflight = data / f"upload-{os.getpid()}-{threading.get_ident()}.active"
        try:
            inflight.touch(exist_ok=False)
            if gate.exists():
                self.close_connection = True
                return self.send(503, {"message": "The dashboard is starting a service update. Please retry shortly."})
            return self.proxy("POST", self.rfile)
        finally:
            inflight.unlink(missing_ok=True)

    def do_GET(self):
        visual = self.server.visual
        if urlsplit(self.path).path == "/best-full.ply":
            return self.best_full_download()
        if urlsplit(self.path).path == "/best-detail":
            return self.best_archive_detail(visual.best_detail)
        path = self.route()
        if path is None:
            return self.send(404, {"message": "Not found"})
        if path == "":
            return self.send(200, (FRONTEND / "home.html").read_bytes(), "text/html; charset=utf-8")
        if path.startswith("assets/"):
            return self.asset(path[7:])
        job = re.fullmatch(r"job/([a-f0-9]{32})/(.*)", path)
        if job and visual.state(job[1]):
            job_id, tail = job.groups()
            if tail == "":
                return self.send(200, (FRONTEND / "job.html").read_bytes(), "text/html; charset=utf-8")
            if tail == "live.json":
                return self.send(200, visual.status(job_id))
            if tail == "rover.json":
                motion = visual.data / job_id / "motion"
                source, poses = visual.rover.poses(motion)
                frames = visual.rover.frames(motion)
                current = visual.status(job_id)
                settled = None
                for line in reversed(current["recent"]):
                    if match := re.search(r"Strip \d+, measured row \d+, settled at ([\d.]+) s", line):
                        settled = float(match[1])
                        break
                capturing = (current["phase"] == "rover" and settled is not None and
                             (not frames or frames[-1]["t"] < settled - 0.02))
                return self.send(200, {"source": source, "poses": poses, "frames": frames, "capturing": capturing})
            if wrist := re.fullmatch(r"wrist/([0-9]{1,5})", tail):
                motion = visual.data / job_id / "motion"
                try:
                    sample = visual.rover.sample(motion, int(wrist[1]))
                except (OSError, ValueError, KeyError):
                    sample = None
                if sample is None:
                    return self.send(404, {"message": "Exposure not sealed"})
                return self.send(200, sample, "application/octet-stream")
            if sample := re.fullmatch(r"sample/([01])/([0-9]{1,2})", tail):
                data, exists = visual.sample(job_id, int(sample[1]), int(sample[2]))
                if data is not None:
                    return self.send(200, data, "application/octet-stream")
                return self.send(202 if exists else 404, {"status": "preparing display subset" if exists else "not sealed"})
        self.proxy("GET")

    def do_HEAD(self):
        if urlsplit(self.path).path == "/best-full.ply":
            return self.best_full_download(head=True)
        self.send_response(404)
        self.send_header("Content-Length","0")
        self.end_headers()

    def best_full_download(self,head=False):
        from best_detail import FINAL
        try:
            receipt = json.loads((FINAL/"aggregate-export.json").read_bytes())
            source = FINAL/"aggregate.ply"
            size = source.stat().st_size
            if size!=receipt["bytes"] or receipt["file"]!="aggregate.ply":
                raise ValueError("Archive mismatch")
        except (OSError,ValueError,KeyError):
            self.send_response(503)
            self.send_header("Content-Length","0")
            self.end_headers()
            return
        etag = '"' + receipt["sha256"] + '"'
        start,stop = 0,size-1
        partial = False
        request_range = self.headers.get("Range")
        if request_range and (not self.headers.get("If-Range") or self.headers["If-Range"]==etag):
            match = re.fullmatch(r"bytes=([0-9]{0,20})-([0-9]{0,20})",request_range)
            if match and (match[1] or match[2]):
                if match[1]:
                    start = int(match[1])
                    stop = min(size-1,int(match[2])) if match[2] else size-1
                else:
                    start = max(0,size-int(match[2]))
                partial = 0<=start<=stop<size
            if not partial:
                self.send_response(416)
                self.send_header("Content-Range",f"bytes */{size}")
                self.send_header("Content-Length","0")
                self.end_headers()
                return
        gate = self.server.visual.full_downloads
        if not head and not gate.acquire(blocking=False):
            self.send_response(503)
            self.send_header("Retry-After","30")
            self.send_header("Content-Length","0")
            self.end_headers()
            return
        try:
            length = stop-start+1
            self.send_response(206 if partial else 200)
            self.send_header("Content-Type","application/octet-stream")
            self.send_header("Content-Disposition",'attachment; filename="gray-matter-best-full-scan.ply"')
            self.send_header("Content-Length",str(length))
            self.send_header("Accept-Ranges","bytes")
            self.send_header("ETag",etag)
            self.send_header("Cache-Control","no-store")
            self.send_header("X-Content-Type-Options","nosniff")
            if partial:
                self.send_header("Content-Range",f"bytes {start}-{stop}/{size}")
            self.end_headers()
            if not head:
                with source.open("rb") as stream:
                    stream.seek(start)
                    while length:
                        chunk = stream.read(min(length,1024*1024))
                        if not chunk:
                            raise OSError("Incomplete archive")
                        self.wfile.write(chunk)
                        length -= len(chunk)
        except OSError:
            self.close_connection = True
        finally:
            if not head:
                gate.release()

    def best_archive_detail(self, detail):
        try:
            params = parse_qs(urlsplit(self.path).query)
            values = [float(params[name][0]) for name in ("x","y","z","r")]
            if (not np.isfinite(values).all() or max(map(abs,values[:3]))>100
                    or not 0.125<=values[3]<=32):
                raise ValueError("Region out of range")
            native = params.get("native",["0"])[0]=="1" and values[3]<=1.5
        except (ValueError,KeyError,IndexError):
            return self.detail_response(400,b'{"message":"Invalid detail region"}',"application/json")
        if not detail.gate.acquire(blocking=False):
            return self.detail_response(429,b'{"message":"Detail service busy"}',"application/json")
        try:
            body = detail.query(*[round(v,4) for v in values],native)
            return self.detail_response(200,body,"application/octet-stream")
        except FileNotFoundError:
            return self.detail_response(503,b'{"message":"Detailed archive index is preparing"}',"application/json")
        except (OSError,ValueError):
            return self.detail_response(503,b'{"message":"Detailed archive is unavailable"}',"application/json")
        finally:
            detail.gate.release()

    def detail_response(self,status,body,kind):
        self.send_response(status)
        self.send_header("Content-Type",kind)
        self.send_header("Content-Length",str(len(body)))
        self.send_header("Access-Control-Allow-Origin","https://amogh0109.github.io")
        self.send_header("Cache-Control","public, max-age=180" if status==200 else "no-store")
        self.send_header("X-Content-Type-Options","nosniff")
        self.end_headers()
        try:
            self.wfile.write(body)
        except OSError:
            self.close_connection = True

    def asset(self, name):
        project = self.server.visual.project
        static = {"style.css": (FRONTEND / "style.css", "text/css"), "live.js": (FRONTEND / "live.js", "text/javascript"),
                  "rover.js": (FRONTEND / "rover.js", "text/javascript"),
                  "home.js": (FRONTEND / "home.js", "text/javascript"),
                  "three.module.js": (project / "node_modules/three/build/three.module.js", "text/javascript"),
                  "three.core.js": (project / "node_modules/three/build/three.core.js", "text/javascript"),
                  "OrbitControls.js": (project / "node_modules/three/examples/jsm/controls/OrbitControls.js", "text/javascript"),
                  "STLLoader.js": (project / "node_modules/three/examples/jsm/loaders/STLLoader.js", "text/javascript"),
                  "hangar.stl": (project / "public/models/Hangar_model.stl", "application/octet-stream")}
        if name == "p40.bin":
            from rebuild.display import product
            return self.send(200, product("p40-gst"), "application/octet-stream")
        if name == "rover.bin":
            return self.send(200, self.server.visual.rover.geometry(), "application/octet-stream")
        if name in static:
            source, kind = static[name]
            if source.is_file():
                return self.send(200, source.read_bytes(), kind)
        return self.send(404, {"message": "Not found"})

    def proxy(self, method, body=None):
        connection = http.client.HTTPConnection("127.0.0.1", self.server.backend_port, timeout=180)
        headers = {"Host": f"127.0.0.1:{self.server.backend_port}"}
        for key in ("Range", "If-Range", "Content-Type", "Content-Length"):
            if self.headers.get(key):
                headers[key] = self.headers[key]
        try:
            if method == "POST":
                connection.putrequest(method, self.path, skip_host=True)
                for key, value in headers.items():
                    connection.putheader(key, value)
                connection.endheaders()
                remaining = int(headers["Content-Length"])
                while remaining:
                    chunk = body.read(min(remaining, 1024 * 1024))
                    if not chunk:
                        raise OSError("Incomplete upload")
                    connection.send(chunk)
                    remaining -= len(chunk)
            else:
                connection.request(method, self.path, headers=headers)
            response = connection.getresponse()
            self.send_response(response.status)
            for key in ("Content-Type", "Content-Length", "Content-Disposition", "Content-Range", "Accept-Ranges", "ETag"):
                if value := response.getheader(key):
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
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--backend-port", type=int, default=8765)
    args = parser.parse_args()
    project, data = args.project.resolve(strict=True), args.data.resolve(strict=True)
    sys.path.insert(0, str(project))
    os.chdir(project)
    token = read(data / "access.json")["token"]
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.visual = VisualState(project, data, token)
        server.backend_port = args.backend_port
        print(f"Interactive judge dashboard ready on {args.port}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
