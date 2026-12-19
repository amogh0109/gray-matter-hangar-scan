"""Bounded split checks. Optional real NTFS pair, native tile and read-only archived rays."""
from io import BytesIO
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
from unittest import TestCase,skipUnless
from unittest.mock import patch
from zipfile import ZipFile

import numpy as np
from . import native,runner,service_jobs as jobs,split_storage as s

RAYS=80555*32446
OPT_IN=os.environ.get("SPLIT_TEST_PRIMARY") and os.environ.get("SPLIT_TEST_SECONDARY")


class Bounds(TestCase):
    def setUp(self):
        self.enterContext(patch.dict(os.environ,{s.ROOT_ENV:"guard",s.EXTRA_ENV:"512",
            "GRAYMATTER_OTHER_RESERVE_GIB":"1","GRAYMATTER_LAYOUT":"trial-p40-gst"}))

    def test_limits(self):
        phases,b=s.budget(RAYS,16,750_000_000,runner.MAX_UPLOAD)
        a=max(phases.values())
        self.assertEqual(a,26_552_368_960+s.GiB)
        self.assertEqual(b,14_905_580_032)
        with patch.object(s,"volumes",return_value=("secondary","test")):
            for x,y,want in [(a,b,750000000),(a-1,b,749999999),(a,b-1,749999999)]:
                with patch.object(s,"available",side_effect=[x,y]):
                    self.assertEqual(s.capacity("primary",RAYS,16,runner.MAX_UPLOAD),want)
            phases,b=s.budget(RAYS,16,native.MAX_POINTS,runner.MAX_UPLOAD)
            a=max(phases.values())
            for x,y in [(a-1,b),(a,b-1)]:
                with patch.object(s,"available",side_effect=[x,y]),self.assertRaises(OSError):
                    runner.check_space(Path.cwd(),"1/1",runner.MAX_UPLOAD)

    def test_reserves_and_admission(self):
        with patch.object(s,"volumes",return_value=("secondary","test")):
            for a,b in [(5*s.GiB-1,50*s.GiB),(50*s.GiB,4*s.GiB+511*s.MiB)]:
                with patch.object(s,"available",side_effect=[a,b]),self.assertRaises(OSError):
                    s.guard_pair("primary",0,0)
        with patch.object(s,"capacity",return_value=749999999):
            self.assertFalse(jobs.storage_ready(Path.cwd()))
        with patch.dict(os.environ,{s.EXTRA_ENV:"-1"}),self.assertRaises(ValueError):
            s.extra()

    def test_no_aliases(self):
        with tempfile.TemporaryDirectory() as name:
            root=Path(name)
            child=root/"primary"
            child.mkdir()
            with self.assertRaises(ValueError):
                s.initialize(child,root/"scanlab-merged")
            for p in [Path(root.anchor),Path("relative"),child/"..",root/"alias:stream"]:
                with self.assertRaises((ValueError,OSError)):
                    s.safe_dir(p)
            # Historical single-volume jobs cannot be redirected by new server settings.
            self.assertEqual(s.output(child,"merged.ply"),child/"merged.ply")
            self.assertFalse((root/"scanlab-merged").exists())


@skipUnless(OPT_IN,"Set SPLIT_TEST_PRIMARY and SPLIT_TEST_SECONDARY to dedicated NTFS parents")
class Pair(TestCase):
    def setUp(self):
        a,b=(s.safe_dir(os.environ["SPLIT_TEST_"+k]) for k in ("PRIMARY","SECONDARY"))
        s.distinct(a,b)
        if min(s.available(a),s.available(b))<6*s.GiB:
            self.skipTest("Less than 6 GiB free. No writes.")
        self.a=Path(self.enterContext(tempfile.TemporaryDirectory(dir=a,prefix="scanlab-check-")))
        self.b=Path(self.enterContext(tempfile.TemporaryDirectory(dir=b,prefix="scanlab-check-")))
        self.dest=self.b/"scanlab-merged"
        s.initialize(self.a,self.dest)
        self.enterContext(patch.dict(os.environ,{s.ROOT_ENV:str(self.dest),s.EXTRA_ENV:"512",
            "GRAYMATTER_OTHER_RESERVE_GIB":"0","GRAYMATTER_LAYOUT":"trial-p40-gst"}))
        self.out=self.a/"job"
        self.out.mkdir()
        s.bind(self.out)

    def test_refuse_unsafe(self):
        with self.assertRaises(FileExistsError):
            s.initialize(self.a,self.dest)
        with self.assertRaises(FileExistsError):
            s.bind(self.out)
        with patch.dict(os.environ,{s.ROOT_ENV:str(self.a)}),self.assertRaises(ValueError):
            s.output(self.out,"merged.ply")
        alternate=self.b/"other"
        alternate.mkdir()
        s.initialize(self.a,alternate/"scanlab-merged")
        with patch.dict(os.environ,{s.ROOT_ENV:str(alternate/"scanlab-merged")}),self.assertRaises(ValueError):
            s.output(self.out,"merged.ply")
        sealed=s.output(self.out,"merged.ply")
        sealed.parent.mkdir()
        sealed.hardlink_to(self.dest/s.TAG)
        with self.assertRaises(ValueError):
            s.output(self.out,"merged.ply")

    def test_abort_while_writing(self):
        (self.out/"scan.ply").write_bytes(b"x"*12)
        for drive in (self.a.drive,self.b.drive):
            reads=[]
            def shrinking(p):
                reads.append(Path(p).drive)
                return 0 if len(reads)>4 and reads[-1]==drive else 40*s.GiB
            with patch.object(s,"available",side_effect=shrinking),self.assertRaises(OSError):
                s.merge_stream(self.out,0,1,[])
            self.assertGreater(len(reads),4)
            self.assertFalse(s.binding(self.out).exists())
            self.assertEqual((self.out/"scan.ply").read_bytes(),b"x"*12)
        for n in (0,2):
            with self.assertRaises(OSError):
                s.merge_stream(self.out,0,n,[])
            self.assertFalse(s.binding(self.out).exists())
        for amounts in ([4*s.GiB,30*s.GiB],[30*s.GiB,5*s.GiB],[30*s.GiB,30*s.GiB]):
            with patch.object(s,"available",side_effect=amounts):
                self.assertEqual(s.mobile_ready(self.out,700000000,1280*720),min(amounts)>5*s.GiB)

    def test_worker_recovery(self):
        d=self.a/"interrupted"
        out=d/"result"
        out.mkdir(parents=True)
        s.bind(out)
        jobs.write(d/"job.json",dict(state="working"))
        raw=out/".measured"
        raw.mkdir()
        slot=s.binding(out)
        slot.mkdir()
        for f in [slot/"merged.ply.tmp",raw/"S01.ranges",raw/"S11.candidate",out/"scan.ply.part"]:
            f.write_bytes(b"incomplete")
        (out/"scan.ply").write_bytes(b"sealed")
        jobs.recover(d)
        self.assertEqual(jobs.get_state(d)["state"],"failed")
        self.assertFalse(any(p.exists() for p in (raw,slot,out/"scan.ply.part")))
        self.assertEqual((out/"scan.ply").read_bytes(),b"sealed")
        s.cleanup(out)

    def test_sealed_recovery(self):
        d=self.a/"sealed"
        out=d/"result"
        out.mkdir(parents=True)
        s.bind(out)
        from . import mobile_scan
        mobile_scan.write_ply(out/"scan.ply",np.ones((1,3),"<f4"))
        _,offset=runner.cloud_layout(out/"scan.ply")
        mobile_scan.merge_stream(out,offset,1,[])
        merged=s.output(out,"merged.ply")
        digest=runner.digest(merged)
        jobs.write(out/"summary.json",dict(merged_sha256=digest))
        ids=dict(upload_sha256="a"*64,source_manifest_sha256="b"*64)
        jobs.write(d/"job.json",dict(state="working",**ids))
        jobs.write(out/"request.json",dict(key=d.name,summary_sha256=runner.digest(out/"summary.json"),**ids))
        jobs.recover(d)
        self.assertEqual(jobs.get_state(d)["state"],"done")
        self.assertEqual(runner.digest(merged),digest)
        # Lost binding must fail closed, even when a local same-name file exists.
        (out/"merged.ply").write_bytes(b"wrong")
        jobs.write(d/"job.json",dict(state="working",**ids))
        with patch.dict(os.environ,{s.ROOT_ENV:str(self.a)}):
            jobs.recover(d)
        self.assertEqual(jobs.get_state(d)["state"],"failed")
        self.assertTrue(jobs.get_state(d)["cleanup_pending"])
        self.assertEqual(runner.digest(merged),digest)

    def test_native_failure_cleanup(self):
        out=self.a/"native"
        def fail(path,config,grid,seed,out,scratch,*args):
            (scratch/"S01.ranges").write_bytes(b"incomplete")
            (scratch/"S02.candidate").write_bytes(b"incomplete")
            (out/"evidence"/"saved").write_bytes(b"sealed")
            raise OSError("Injected interruption")
        with patch.object(native,"sweep",side_effect=fail),patch("rebuild.native_stream.Collector"),\
                patch.object(s,"available",return_value=40*s.GiB),self.assertRaisesRegex(OSError,"Injected"):
            native.run_native(None,out)
        self.assertFalse((out/".measured").exists())
        self.assertEqual((out/"evidence"/"saved").read_bytes(),b"sealed")

    @skipUnless(os.environ.get("SPLIT_TEST_GPU"),"Opt-in two-column GPU tile")
    def test_cuda_tile(self):
        from .native_sensor import Station
        from . import p40_trial,scene_layout
        config,grid,_=native.sensor_settings()
        setup=native.rig(scene_layout.stations(),42017)
        model=native.scene(runner.ROOT/"public/challenges/die/die.stl",setup,
                           p40_trial.provider(scene_layout.name()))
        station=Station(model,setup[0],config,42017)
        # Full native pitch across the uint32 half boundary. No alignment or survey claim.
        start=2**31//len(grid[1])
        block=station.sample(start,2)
        self.assertEqual(block.shape,(2,32446))
        self.assertTrue(np.any(block>0))
        raw=self.out/".measured"
        raw.mkdir()
        native.guard(raw,block.nbytes)
        block.tofile(raw/"S01.ranges")
        np.testing.assert_array_equal(np.fromfile(raw/"S01.ranges","<f4"),block.ravel())
        print("Native tile",block.size,"rays",np.count_nonzero(block>0),"valid")
        s.cleanup(self.out)
        self.assertFalse(raw.exists())

    @skipUnless(os.environ.get("PRIVATE_ARCHIVE"),"Supply read-only native Safety archive")
    def test_measured_merge(self):
        from . import mobile_scan,export_run,test_private_service
        src=Path(os.environ["PRIVATE_ARCHIVE"])
        # Decode real S01 records using only the measured registration and exact angular grid.
        with np.load(src/"evidence/S01.npz",allow_pickle=False) as frame:
            a,e=frame["full_azimuth"],frame["full_elevation"]
            pose=SimpleNamespace(origin=frame["origin"],rotation=frame["rotation"])
        rows=np.fromfile(src/"evidence/S01.bin",dtype=native.EVIDENCE,count=4096)
        xyz=native.project((np.cos(a),np.sin(a),np.cos(e),np.sin(e)),rows["ray_index"],rows["range_m"],pose)
        def first(file,count):
            offset=runner.cloud_layout(file)[1]
            return np.fromfile(file,dtype="<f4",count=count*3,offset=offset).reshape(-1,3)
        np.testing.assert_array_equal(xyz,first(src/"scan.ply",4096))
        mobile=first(src/"mobile.ply",1024)
        # Local scoped HTTP inspection exercises the real allowlist and range handler.
        client=test_private_service.PrivateTests()
        client.setUp()
        self.addCleanup(client.doCleanups)
        client.root=self.a
        client.d=self.a/client.key
        out=client.d/"result"
        out.mkdir(parents=True)
        s.bind(out)
        jobs.write(client.d/"job.json",dict(state="done",expires=4102444800,
                   token_sha256=jobs.token_hash(client.token)))
        mobile_scan.write_ply(out/"scan.ply",xyz)
        mobile_scan.write_ply(out/"mobile.ply",mobile)
        count,offset=runner.cloud_layout(out/"scan.ply")
        n=count+len(mobile)
        mobile_scan.merge_stream(out,offset,n,[mobile])
        merged=s.output(out,"merged.ply")
        self.assertTrue(merged.is_file() and not (out/"merged.ply").exists())
        self.assertEqual(merged.drive,self.b.drive)
        self.assertEqual(list(merged.parent.iterdir()),[merged])
        np.testing.assert_array_equal(runner.read_cloud(merged)[1],np.concatenate([xyz,mobile]))
        checksum=runner.digest(merged)
        with self.assertRaises(FileExistsError):
            s.merge_stream(out,offset,n,[mobile])
        s.cleanup(out)
        self.assertEqual(runner.digest(merged),checksum)
        self.assertEqual(s.output(out,"merged.ply"),merged)
        jobs.write(out/"summary.json",dict(merged_sha256=checksum))
        with client.listen():
            url="/runs/"+client.key+"/"
            self.assertEqual(client.request(url+"merged.ply")[0],404)
            access=client.access()
            self.assertEqual(client.request(url+s.BIND,headers=access)[0],404)
            status,headers,body=client.request(url+"merged.ply",headers=access|{"Range":"bytes=100-399"})
            self.assertEqual(status,206)
            self.assertEqual(headers["ETag"],'"'+checksum+'"')
            self.assertEqual(body,merged.read_bytes()[100:400])
            self.assertEqual(client.request(url+"merged.ply",headers=access)[2],merged.read_bytes())
        # Only the output resolver and ZIP stream are tested here, no omitted stations invented.
        with patch.object(export_run,"artifacts",return_value=["scan.ply"]),\
                patch.object(export_run,"read_json",return_value=runner.read_json(src/"run.json")):
            files=export_run.entries(out)
        self.assertEqual(files["merged.ply"],merged)
        self.assertNotIn(s.BIND,files)
        buf=BytesIO()
        with patch.object(export_run,"timing",return_value={}):
            export_run.stream(buf,out,files)
        with ZipFile(buf) as z:
            self.assertEqual(z.read("merged.ply"),merged.read_bytes())
        print("Bounded measured replay",count,len(mobile),n,checksum)
