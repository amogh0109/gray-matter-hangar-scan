"""Keep the authorized judge delivery link running on this Windows GPU host."""

import argparse
import ctypes
import json
import os
import re
import socket
import subprocess
import sys
import time
import urllib.request
from datetime import datetime, timezone
from pathlib import Path


PORT = 8765
PUBLIC_URL = re.compile(r"https://[a-z0-9-]+\.trycloudflare\.com")
INTERVAL = 45
REPO = "amogh0109/gray-matter-hangar-scan"


def log(root, message):
    with (root / "uptime.log").open("a", encoding="utf-8") as stream:
        stream.write(f"{datetime.now(timezone.utc).isoformat()} {message}\n")


def healthy(origin, access):
    try:
        with urllib.request.urlopen(f"{origin}/judge/{access}/health", timeout=15) as response:
            return response.status == 200 and json.load(response).get("ready") is True
    except (OSError, ValueError):
        return False


def listening(port=PORT):
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=2):
            return True
    except OSError:
        return False


def start_gateway(project, root):
    with (root / "gateway-recovery.log").open("ab") as stream:
        return subprocess.Popen([sys.executable, "-B", "-u", str(project / "submission/hosting/judge_gateway.py"),
                                 "--project", str(project), "--data", str(root / "jobs"), "--port", str(PORT)],
                                cwd=project, stdout=stream, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                creationflags=subprocess.CREATE_NO_WINDOW)


def start_visual(project, root, port):
    with (root / "visual-gateway-recovery.log").open("ab") as stream:
        return subprocess.Popen([sys.executable, "-B", "-u", str(project / "submission/hosting/visual_gateway.py"),
                                 "--project", str(project), "--data", str(root / "jobs"),
                                 "--port", str(port), "--backend-port", str(PORT)],
                                cwd=project, stdout=stream, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                creationflags=subprocess.CREATE_NO_WINDOW)


def jobs_idle(root):
    try:
        for path in (root / "jobs").glob("*.state.json"):
            if json.loads(path.read_bytes())["status"] in ("queued", "running"):
                return False
        return not any((root / "jobs").glob("upload-*.active"))
    except (OSError, ValueError, KeyError):
        return False


def upgrade_backend(project, root, access):
    """Reload only an idle judge gateway to activate the deployment observer."""
    request = root / "enable-rover-telemetry.request"
    if not request.exists() or not jobs_idle(root):
        return
    lock = root / "jobs/backend-upgrade.lock"
    lock.touch()
    try:
        if not jobs_idle(root):
            return
        command = (
            "$listener=Get-NetTCPConnection -LocalPort 8765 -State Listen -ErrorAction Stop; "
            "$proc=Get-CimInstance Win32_Process -Filter ('ProcessId='+$listener.OwningProcess); "
            "if($proc.CommandLine -like '*submission*hosting*judge_gateway.py*') "
            "{Stop-Process -Id $proc.ProcessId} else {exit 1}"
        )
        subprocess.run(["powershell.exe", "-NoProfile", "-NonInteractive", "-Command", command],
                       check=True, capture_output=True, timeout=15)
        for _ in range(15):
            if not listening():
                break
            time.sleep(0.5)
        if listening():
            return
        start_gateway(project, root)
        for _ in range(12):
            if healthy(f"http://127.0.0.1:{PORT}", access):
                request.unlink(missing_ok=True)
                log(root, "Idle gateway upgraded to deployment-only live rover observer.")
                return
            time.sleep(1)
    except (OSError, subprocess.SubprocessError):
        log(root, "Idle gateway upgrade deferred; retrying safely.")
    finally:
        lock.unlink(missing_ok=True)


def start_tunnel(root, access, port=PORT):
    filename = root / f"tunnel-recovery-{int(time.time())}.log"
    with filename.open("wb") as stream:
        process = subprocess.Popen([str(root / "cloudflared.exe"), "tunnel", "--no-autoupdate", "--url",
                                    f"http://127.0.0.1:{port}"], stdin=subprocess.DEVNULL,
                                   stdout=stream, stderr=subprocess.STDOUT, creationflags=subprocess.CREATE_NO_WINDOW)
    for _ in range(30):
        if process.poll() is not None:
            break
        match = PUBLIC_URL.search(filename.read_text(encoding="utf-8", errors="replace"))
        if match and healthy(match.group(), access):
            return process, match.group()
        time.sleep(2)
    if process.poll() is None:
        process.terminate()
    return None, None


def update_pages(root, origin):
    pages = root / "pages"
    config = pages / "backend.json"
    config.write_text(json.dumps({"origin": origin}) + "\n", encoding="utf-8")
    subprocess.run(["git", "add", "backend.json"], cwd=pages, check=True, capture_output=True)
    diff = subprocess.run(["git", "diff", "--cached", "--quiet"], cwd=pages)
    if diff.returncode == 1:
        subprocess.run(["git", "commit", "-m", "Refresh live simulation gateway"], cwd=pages, check=True, capture_output=True)
    token = subprocess.check_output(["gh", "auth", "token", "--hostname", "github.com", "--user", "amogh0109"], text=True).strip()
    env = os.environ.copy()
    env["GH_TOKEN"] = token
    subprocess.run(["git", "-c", "credential.helper=", "-c", "credential.helper=!gh auth git-credential", "push", "origin", "gh-pages"],
                   cwd=pages, env=env, check=True, capture_output=True, timeout=60)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project", type=Path, required=True)
    parser.add_argument("--root", type=Path, required=True)
    args = parser.parse_args()
    root = args.root.resolve(strict=True)
    project = args.project.resolve(strict=True)
    access = json.loads((root / "jobs/access.json").read_text(encoding="utf-8"))["token"]
    origin = json.loads((root / "pages/backend.json").read_text(encoding="utf-8-sig"))["origin"]
    visual_config = root / "visual-ui-config.json"
    public_port = json.loads(visual_config.read_text(encoding="utf-8-sig"))["port"] if visual_config.exists() else PORT
    # Process-scoped sleep prevention; releasing this monitor restores the previous OS policy.
    ctypes.windll.kernel32.SetThreadExecutionState(0x80000001)
    log(root, "Monitor started; local system sleep prevention requested. Source branch unchanged.")
    failures = 0
    tunnel = None
    pending_origin = None
    while True:
        if (root / "stop-monitor.request").exists():
            log(root, "Operator requested monitor stop.")
            break
        backend = healthy(f"http://127.0.0.1:{PORT}", access)
        local = backend and (public_port == PORT or healthy(f"http://127.0.0.1:{public_port}", access))
        remote = healthy(origin, access) if local else False
        log(root, f"backend={backend} local={local} external={remote} origin={origin}")
        if not backend and not listening():
            try:
                start_gateway(project, root)
                log(root, "Started replacement gateway after loopback listener disappeared.")
            except OSError:
                log(root, "Gateway restart failed; will retry.")
        if backend:
            upgrade_backend(project, root, access)
        if public_port != PORT and not listening(public_port):
            try:
                start_visual(project, root, public_port)
                log(root, "Started replacement visualization gateway.")
            except OSError:
                log(root, "Visualization gateway restart failed; will retry.")
        if local and not remote:
            failures += 1
        else:
            failures = 0
        if failures >= 3 and pending_origin is None:
            try:
                if tunnel and tunnel.poll() is None:
                    tunnel.terminate()
                tunnel, replacement = start_tunnel(root, access, public_port)
                if replacement:
                    origin = replacement
                    pending_origin = replacement
                    failures = 0
                    log(root, f"Recovered tunnel {origin}; publishing updated Pages backend URL.")
            except OSError:
                log(root, "Tunnel restart failed; will retry.")
        if pending_origin:
            try:
                update_pages(root, pending_origin)
                log(root, "Updated GitHub Pages gateway configuration.")
                pending_origin = None
            except (OSError, subprocess.SubprocessError):
                log(root, "Pages update failed; will retry.")
        time.sleep(INTERVAL)
    ctypes.windll.kernel32.SetThreadExecutionState(0x80000000)


if __name__ == "__main__":
    main()
