"""Network-to-evidence tests. No canned run is loaded by the runner."""
from http.server import ThreadingHTTPServer
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import threading
import time
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from . import web, mobile, runner
from .engine_tests import test_piece as piece, verify_run


class EndToEnd(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.out = Path(temp.name).resolve()
        self.enterContext(patch.object(web, "RUNS", self.out))
        server = ThreadingHTTPServer(("127.0.0.1",0),web.Handler)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        threading.Thread(target=server.serve_forever,daemon=True).start()
        self.url = "http://127.0.0.1:"+str(server.server_port)

    def request(self, path, data=None):
        req = Request(self.url+path,data,{"Content-Type":"application/octet-stream","X-Profile":"preview"})
        with urlopen(req,timeout=30) as response:
            return response.read()

    def upload(self, data):
        key = json.loads(self.request("/scan",data))["key"]
        base = "/runs/"+key+"/"
        until = time.monotonic()+300
        self.live_frames = set()
        while time.monotonic()<until:
            result=json.loads(self.request(base+"status.json"))
            if result["state"]!="working":
                self.assertEqual(result["state"],"done",result)
                return self.out/key,base
            if result.get("camera") and not result.get("camera_closed"):
                frame = result["camera"]
                with urlopen(self.url+base+"camera/"+frame["file"],timeout=10) as res:
                    self.assertEqual(res.headers["Cache-Control"],"no-store")
                    self.assertEqual(res.headers["Content-Type"],"image/jpeg")
                    self.assertTrue(res.read().startswith(b"\xff\xd8"))
                self.live_frames.add(frame["frame"])
                if result.get("route"):
                    self.assertIn("replans",result["route"])
            time.sleep(.3)
        self.fail("Upload did not complete")

    def test_invalid_input_and_isolation(self):
        with patch.object(runner.shutil,"disk_usage") as usage:
            usage.return_value.free=520*1024**2
            with self.assertRaisesRegex(OSError,"reserve"):
                runner.check_space(self.out,"1/16")
        req=Request(self.url+"/scan",b"invalid",{"Content-Type":"application/octet-stream","X-Profile":"unsupported"})
        with self.assertRaises(HTTPError) as invalid:
            urlopen(req,timeout=5)
        self.assertEqual(invalid.exception.code,400)
        req=Request(self.url+"/scan",b"invalid",{"Content-Type":"application/octet-stream","X-Mobile-Profile":"unknown"})
        with self.assertRaises(HTTPError) as invalid:
            urlopen(req,timeout=5)
        self.assertEqual(invalid.exception.code,400)
        for path,data,expected in (("/scan",b"bad",400),("/../RULES.md",None,404),
                                   ("/runs/"+"0"*24+"/scan.ply",None,404)):
            with self.assertRaises(HTTPError) as caught:
                self.request(path,data)
            self.assertEqual(caught.exception.code,expected)
        self.assertIn(b"Run supplied 787",self.request("/"))
        self.assertIn(b"OrbitControls",self.request("/viewer.js"))
        self.assertEqual(len(json.loads(self.request("/guides.json"))["stations"]),9)

    def test_saved_fixed_run_and_camera_isolation(self):
        key = "f"*24
        folder = self.out/key
        folder.mkdir()
        (folder/"summary.json").write_text('{"points":0}')
        base = "/runs/"+key+"/"
        self.assertEqual(json.loads(self.request(base+"status.json"))["state"], "done")
        for name in ("camera/../summary.json","camera/index.json","camera/other.jpg",
                     "mobile.ply","merged.ply","whole-3mm.json"):
            with self.assertRaises(HTTPError) as caught:
                self.request(base+name)
            self.assertEqual(caught.exception.code,404)

    def test_native_limits_and_dense_ids(self):
        from . import scene_layout
        ids=[s["id"] for s in scene_layout.stations("trial-dense16")]
        self.assertEqual(ids,[*range(1,10),*range(11,18)])
        self.assertEqual(len(runner.fixed_files("1/1",ids)),35)
        with patch("rebuild.scene_layout.name",return_value="trial-dense16"), patch.object(runner.shutil,"disk_usage") as usage:
            usage.return_value.free=28_535_126_015
            with self.assertRaises(OSError):
                runner.check_space(self.out,"1/1")
            usage.return_value.free=28_535_126_016
            runner.check_space(self.out,"1/1")
        for suffix in ("evidence/S17.bin","evidence/S11.npz","evidence/mobile_support.npz"):
            self.assertTrue(web.ALLOWED.fullmatch("/runs/"+"1"*24+"/"+suffix))
        self.assertIsNone(web.ALLOWED.fullmatch("/runs/"+"1"*24+"/evidence/S10.bin"))

    def test_retention_mapping(self):
        import numpy as np
        from .verify_bundle import audit_retention
        fusion = dict(raw_points=5,resolution=[1280,720],range_m=[.3,3.],
                      retention=dict(retained=2,insufficient_support=1,depth_disagreement=1,
                                     unstable_neighborhood=0,point_budget=1),
                      frames=[dict(raw_start=0,raw_count=3,start=0,added=1),
                              dict(raw_start=3,raw_count=2,start=1,added=1)])
        ev = dict(raw_pixel=np.arange(5),raw_depth_mm=np.arange(1000,1005),
                  pixel=np.array([1,3]),depth_mm=np.array([1001,1003]),reason=np.array([1,0,2,0,4]))
        self.assertEqual(audit_retention(fusion,ev),fusion["retention"])
        ev["reason"][-1]=5
        with self.assertRaises(AssertionError):
            audit_retention(fusion,ev)
        fusion["retention"].update(point_budget=0,pose_uncertain=1)
        self.assertEqual(audit_retention(fusion,ev),fusion["retention"])
        fusion["retention"].update(pose_uncertain=2)
        with self.assertRaises(AssertionError):
            audit_retention(fusion,ev)
        fusion["retention"].update(pose_uncertain=1)
        ev["depth_mm"][1] += 1
        with self.assertRaises(AssertionError):
            audit_retention(fusion,ev)
        self.assertIsNone(audit_retention({},{}))

    def test_fixed_stage_gate_without_execution(self):
        # Manifest integrity only. Never submit the test fixture to physics.
        key = "e"*24
        stage = self.out/key
        (stage/"evidence").mkdir(parents=True)
        source = self.out/"input.stl"
        source.write_bytes(piece(1,2,1,.1).export(file_type="stl"))
        stage.with_name(key+".scene.sha256").write_text(runner.digest(source))
        for name in runner.FIXED_FILES:
            (stage/name).write_bytes(name.encode())
        (stage/"run.json").write_text(json.dumps(dict(profile="1/16",collisions=[],stations=[dict(id=1)])))
        manifest = dict(profile="1/16",fixed_processing_wall_s=1.,
                        sha256={name:runner.digest(stage/name) for name in runner.FIXED_FILES})
        (stage/"fixed-stage.json").write_text(json.dumps(manifest))
        self.assertEqual(runner.validate_stage(source,stage,"1/16"),manifest)
        base = "/runs/"+key+"/"
        self.assertEqual(json.loads(self.request(base+"status.json"))["state"],"staged")
        self.assertEqual(self.request(base+"scan.ply"),(stage/"scan.ply").read_bytes())
        with patch.object(runner,"finish") as finish, patch("rebuild.engine.run_scan") as acquire:
            dest = self.out/"new-job"
            (stage/"private.json").write_text("{}")
            runner.refresh_motion(source,stage,dest,staged_profile="1/16")
            finish.assert_called_once()
            acquire.assert_not_called()
            self.assertEqual({x.relative_to(dest).as_posix() for x in dest.rglob("*") if x.is_file()},
                             set(runner.FIXED_FILES))
            self.assertTrue(all((stage/n).samefile(dest/n) for n in runner.FIXED_FILES))
        with self.assertRaisesRegex(ValueError,"profile"):
            runner.validate_stage(source,stage,"1/32")
        with self.assertRaisesRegex(ValueError,"Scene"):
            runner.validate_stage(stage/"scan.ply",stage,"1/16")
        (stage/"evidence/S02.npz").write_bytes(b"invalid")
        with self.assertRaisesRegex(ValueError,"observation changed"):
            runner.validate_stage(source,stage,"1/16")
        with patch.object(web,"worker") as worker:
            for bad in (key,"invalid","0"*24):
                req=Request(self.url+"/scan",source.read_bytes(),{"Content-Type":"application/octet-stream",
                            "X-Fixed-Stage":bad,"X-Profile":"1/16"})
                with self.assertRaises(HTTPError) as err:
                    urlopen(req,timeout=5)
                self.assertEqual(err.exception.code,400)
            worker.assert_not_called()

    def test_collision_is_reported_without_output_or_motion(self):
        source = piece(39.3,0,1.178,.20).export(file_type="stl_ascii").encode()
        out,base = self.upload(source)
        self.assertTrue(json.loads(self.request(base+"summary.json"))["stopped"])
        self.assertTrue(json.loads(self.request(base+"run.json"))["collisions"])
        self.assertFalse((out/"scan.ply").exists())
        self.assertFalse((out/"mobile.json").exists())

    def test_stitched_returns_download_and_planning_boundary(self):
        source = piece(3,2,1.5,2.9).export(file_type="stl")
        out,base = self.upload(source)
        with web.BUSY:
            self.assertFalse(list(self.out.glob("*.stl")))
        verify_run(out)
        self.assertEqual(self.request(base+"scan.ply"),(out/"scan.ply").read_bytes())
        summary = json.loads(self.request(base+"summary.json"))
        self.assertGreater(summary["points"],0)
        self.assertEqual(len(self.request(base+"display.bin")),summary["displayed"]*12)
        report = json.loads(self.request(base+"mobile.json"))
        # The upload has been discarded. Replan with just the PLY and a
        # previously empty destination, independent of execution evidence.
        again = mobile.plan(out/"scan.ply",self.out/"independent")
        first = json.loads(self.request(base+"proposal.json"))
        self.assertEqual(again["path"],first["path"])
        self.assertEqual(again["stops"],first["stops"])
        self.assertEqual(report["source_points"],summary["points"])
        self.assertEqual(report["points"],summary["mobile_points"])
        self.assertEqual(summary["merged_points"],summary["points"]+summary["mobile_points"])
        from .verify_bundle import audit
        self.assertEqual(audit(out)["merged_in_order"],summary["merged_points"])
        for name in ("mobile.ply","merged.ply","fusion.json","mobile_evidence.npz"):
            self.assertEqual(self.request(base+name),(out/name).read_bytes())
        frames = json.loads(self.request(base+"camera/index.json"))["frames"]
        self.assertEqual(summary["camera_frames"],len(frames))
        if report["trajectory"]:
            self.assertTrue(frames)
            if len(frames)>30:
                self.assertTrue(self.live_frames)
                self.assertLess(max(self.live_frames),len(frames))
            self.assertEqual(self.request(base+"camera/latest.jpg"),self.request(base+"camera/"+frames[-1]["file"]))
            self.assertTrue(self.request(base+"camera/"+frames[0]["file"]).startswith(b"\xff\xd8"))
        for name in ("S01","S09"):
            self.assertTrue(self.request(base+"evidence/"+name+".npz").startswith(b"PK"))
        with self.assertRaises(FileExistsError):
            runner.run(runner.AIRCRAFT,out)


if __name__=="__main__":
    unittest.main()

