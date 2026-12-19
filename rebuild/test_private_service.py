"""Loopback/temporary-state checks. No acquisition, external calls or write to archived runs."""
from contextlib import contextmanager
from http.client import HTTPConnection
import json
import os
from pathlib import Path
import secrets
from tempfile import TemporaryDirectory
import threading
import time
from unittest import TestCase,skipUnless
from unittest.mock import patch

from . import private_service as svc,service_jobs as jobs,runner


class PrivateTests(TestCase):
    def setUp(self):
        self.root=Path(self.enterContext(TemporaryDirectory()))
        self.enterContext(patch.dict(os.environ,GRAYMATTER_LAYOUT=jobs.LAYOUT))
        self.enterContext(patch.object(jobs,"dispatch"))
        self.key=secrets.token_hex(12)
        self.token=secrets.token_urlsafe(32)
        self.d=self.root/self.key
        self.d.mkdir()
        jobs.write(self.d/"job.json",dict(state="done",message="Saved",expires=time.time()+3600,
                   token_sha256=jobs.token_hash(self.token)))

    @contextmanager
    def listen(self):
        with svc.Listener(self.root,0) as self.server:
            t=threading.Thread(target=self.server.serve_forever,kwargs={"poll_interval":.05})
            t.start()
            try:
                yield
            finally:
                self.server.shutdown()
                t.join()

    def request(self,path,body=None,headers=None):
        conn=HTTPConnection("127.0.0.1",self.server.server_port,timeout=8)
        try:
            h={"Origin":self.server.origin,"X-Scan-Lab":"1","Content-Type":"application/octet-stream"}
            conn.request("POST" if body is not None else "GET",path,body=body,headers=h|dict(headers or {}))
            with conn.getresponse() as r:
                self.assertEqual(r.getheader("Cache-Control").split()[-1],"no-store")
                self.assertEqual(r.getheader("Referrer-Policy"),"no-referrer")
                return r.status,dict(r.headers),r.read()
        finally:
            conn.close()

    def access(self):
        code,h,_=self.request("/access",(self.key+"."+self.token).encode())
        self.assertEqual(code,204)
        cookie=h["Set-Cookie"]
        for item in ["HttpOnly","SameSite=Strict","Path=/runs/"+self.key+"/"]:
            self.assertIn(item,cookie)
        return {"Cookie":cookie.split(";")[0]}

    def test_public_and_limits(self):
        with self.listen():
            self.assertIn(b"data-private",self.request("/")[2])
            self.assertEqual(self.request("/healthz")[0],200)
            self.assertEqual(self.request("/sample",b"")[0],404)
            for extra in ({"X-Profile":"preview"},{"X-Fixed-Stage":"0"*24},
                          {"X-Mobile-Profile":runner.REFERENCE}):
                self.assertEqual(self.request("/scan",b"x"*128,extra)[0],400)
            for extra in ({"Host":"unexpected.invalid"},{"Origin":"https://unexpected.invalid"}):
                self.assertEqual(self.request("/scan",b"x"*128,extra)[0],403)
            self.assertEqual(self.request("/scan",b"x"*16,{"Content-Length":"33554433"})[0],413)
            with patch.object(jobs,"storage_ready",return_value=False):
                self.assertEqual(self.request("/readyz")[0],503)
                self.assertEqual(self.request("/scan",b"x"*128)[0],503)
            with self.server.admission:
                self.assertEqual(self.request("/scan",b"x"*128)[0],429)
            self.assertFalse(any(self.root.glob("*/input.stl")))
            jobs.dispatch.assert_not_called()

    def test_private_links_and_expiry(self):
        with self.listen():
            base="/runs/"+self.key+"/"
            self.assertEqual(self.request(base+"status.json")[0],404)
            self.assertEqual(self.request("/access",b"f"*68)[0],404)
            cookie=self.access()
            code,h,b=self.request(base+"status.json",headers=cookie)
            self.assertEqual(code,200)
            self.assertNotIn(self.token.encode(),b)
            self.assertNotIn(jobs.token_hash(self.token).encode(),b)
            for name in ("../job.json","input.stl","job.json","bundle.zip","mobile-physics-motion.bin",
                         "camera/../index.json","camera/%2e%2e/run.json"):
                self.assertEqual(self.request(base+name,headers=cookie)[0],404)
            other=secrets.token_hex(12)
            (self.root/other).mkdir()
            jobs.write(self.root/other/"job.json",dict(state="done",expires=time.time()+3600,
                       token_sha256=jobs.token_hash(secrets.token_urlsafe(32))))
            self.assertEqual(self.request("/runs/"+other+"/status.json",
                                          headers={"Cookie":"scan_"+other+"="+self.token})[0],404)
            jobs.status(self.d,"done","Expired",expires=time.time()-1)
            self.assertEqual(self.request(base+"status.json",headers=cookie)[0],404)
            self.assertEqual(self.request("/access",(self.key+"."+self.token).encode())[0],404)

    def test_ledger_survives_listener_restart(self):
        with self.listen():
            cookie=self.access()
        with self.listen():
            self.assertEqual(self.request("/runs/"+self.key+"/status.json",headers=cookie)[0],200)
        self.assertTrue((self.d/"job.json").is_file())
        jobs.status(self.d,"working","Running")
        jobs.recover(self.d)
        self.assertEqual(jobs.get_state(self.d)["state"],"failed")
        with jobs.exclusive(self.root/"gpu.lock"):
            with self.assertRaises(OSError):
                with jobs.exclusive(self.root/"gpu.lock"):
                    pass

    def test_scoped_admission_only(self):
        from .engine_tests import test_piece
        data=test_piece(1,2,3).export(file_type="stl")
        manifest=self.root/"files.json"
        manifest.write_text("{}")
        # Exercise admission and durable queuing only. GPU dispatch is disabled.
        with self.listen(),patch.object(runner,"ROOT",self.root),patch.object(jobs,"storage_ready",return_value=True):
            self.assertEqual(self.request("/scan",b"invalid"*20)[0],400)
            code,h,b=self.request("/scan",data)
            self.assertEqual(code,202)
            handle=json.loads(b)
            d=self.root/handle["key"]
            self.assertNotIn(handle["handle"].split(".")[1],(d/"job.json").read_text())
            self.assertEqual((d/"input.stl").read_bytes(),data)
            self.assertEqual(self.request("/scan",data)[0],429)
            self.assertEqual(self.request("/access",handle["handle"].encode())[0],204)
            self.assertEqual(jobs.get_state(d)["state"],"queued")

    def test_envelope_lock(self):
        from .engine_tests import test_piece
        data=test_piece(1,2,3).export(file_type="stl")
        mode="d435f-envelope-v1"
        (self.root/"files.json").write_text("{}")
        with self.listen(),patch.object(runner,"ROOT",self.root),patch.object(jobs,"storage_ready",return_value=True):
            self.server.depth_noise_profile=mode
            self.assertEqual(json.loads(self.request("/guides.json")[2])["depth_noise_profile"],mode)
            self.assertEqual(self.request("/scan",data,{"X-Depth-Noise-Profile":"legacy"})[0],400)
            code,_,b=self.request("/scan",data,{"X-Depth-Noise-Profile":mode})
            self.assertEqual(code,202)
            record=jobs.get_state(self.root/json.loads(b)["key"])
            self.assertEqual(record["depth_noise_profile"],mode)
            self.assertEqual(record["state"],"queued")

    def test_authority(self):
        self.assertEqual(svc.authority("https://scan.invalid"),"scan.invalid")
        for value in ("http://scan.invalid","https://scan.invalid/other","https://user@scan.invalid"):
            with self.assertRaises(ValueError):
                svc.authority(value)

    @skipUnless(os.environ.get("PRIVATE_ARCHIVE"),"Optional immutable result access test")
    def test_completed_archive(self):
        archive=Path(os.environ["PRIVATE_ARCHIVE"]).resolve()
        summary=runner.read_json(archive/"summary.json")
        self.assertEqual(summary["mobile_profile"],runner.SAFETY)
        self.assertFalse(runner.read_json(archive/"request.json")["resume"])
        with self.listen(),patch.object(self.server,"results",return_value=archive):
            cookie=self.access()
            base="/runs/"+self.key+"/"
            for name in ("summary.json","run.json","mobile.json","camera/index.json","request.json","fusion.json",
                         "instrument.json","safety-sensors.json","proposal.json","display.bin","mobile.bin"):
                status,_,body=self.request(base+name,headers=cookie)
                self.assertEqual(status,200,name)
                self.assertEqual(body,(archive/name).read_bytes())
            for name in ("scan.ply","merged.ply","mobile.ply"):
                self.assertEqual(self.request(base+name)[0],404)
                size=(archive/name).stat().st_size
                with (archive/name).open("rb") as stream:
                    for pos in (0,size//2,size-1024):
                        stream.seek(pos)
                        code,h,body=self.request(base+name,headers=cookie|{"Range":f"bytes={pos}-{pos+1023}"})
                        self.assertEqual(code,206)
                        self.assertEqual(h["Content-Range"],f"bytes {pos}-{pos+1023}/{size}")
                        self.assertEqual(body,stream.read(1024))
                self.assertEqual(self.request(base+name,headers=cookie|{"Range":f"bytes={size}-"})[0],416)
