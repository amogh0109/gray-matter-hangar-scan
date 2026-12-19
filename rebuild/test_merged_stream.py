"""Opt-in read-only archive and temporary split stream tests. No survey."""
import hashlib
from http.client import HTTPConnection
import io
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from zipfile import ZipFile

import numpy as np

from . import merged_stream as ms,split_storage as s,runner,service_jobs as jobs
from . import test_private_service as private, test_split_storage as split_tests
from .mobile_scan import write_ply,merge_stream
from .verify_bundle import verify_merge


class ReadOnly(unittest.TestCase):
    @unittest.skipUnless(os.environ.get("STREAM_TEST_ARCHIVE"),"Large read-only comparison")
    def test_original_archive(self):
        folder=Path(os.environ["STREAM_TEST_ARCHIVE"])
        receipt=runner.read_json(folder/"request.json")
        target=receipt["outputs"]["merged_sha256"]
        data=ms.build(folder)
        cloud=ms.Cloud(folder,data)
        self.assertEqual(cloud.digest,target)
        self.assertEqual(runner.digest(folder/"merged.ply"),target)
        self.assertEqual(verify_merge(folder,cloud)[:2],(cloud.rows[0],sum(cloud.rows)))
        client=private.PrivateTests()
        client.setUp()
        self.addCleanup(client.doCleanups)
        base="/runs/"+client.key+"/merged.ply"
        # This old job has no stream index. Expose the read-only in-memory
        # equivalent via a temporary listener only, never write into its folder.
        with client.listen(),patch.object(client.server,"results",return_value=folder),\
                patch.object(s,"output",return_value=cloud),patch.object(s,"enabled",return_value=True):
            self.assertEqual(client.request(base)[0],404)
            cookie=client.access()
            for pos in [0,cloud.layout[1]-4,ms.BLOCK-5,2**32-128,
                        cloud.layout[1]+12*cloud.rows[0]-9,cloud.size-31]:
                with (folder/"merged.ply").open("rb") as original:
                    original.seek(pos)
                    status,_,body=client.request(base,headers=cookie|{"Range":f"bytes={pos}-{pos+127}"})
                    self.assertEqual(status,206)
                    self.assertEqual(body,original.read(128))
            conn=HTTPConnection("127.0.0.1",client.server.server_port,timeout=90)
            self.addCleanup(conn.close)
            conn.request("GET",base,headers=cookie)
            h=hashlib.sha256()
            size=0
            with conn.getresponse() as r:
                self.assertEqual(r.status,200)
                self.assertEqual(int(r.getheader("Content-Length")),cloud.size)
                self.assertEqual(r.getheader("ETag"),'"'+target+'"')
                while part:=r.read(1024*1024):
                    size+=len(part)
                    h.update(part)
            self.assertEqual(size,cloud.size)
            self.assertEqual(h.hexdigest(),target)
            print("Archived authenticated HTTP",cloud.rows,size,len(data),h.hexdigest(),flush=True)


@unittest.skipUnless(split_tests.OPT_IN,"Two dedicated local NTFS parents required")
class Stream(unittest.TestCase):
    def setUp(self):
        a,b=(s.safe_dir(os.environ["SPLIT_TEST_"+k]) for k in ("PRIMARY","SECONDARY"))
        s.distinct(a,b)
        if min(s.available(a),s.available(b))<6*s.GiB:
            self.skipTest("Low free space")
        self.a=Path(self.enterContext(TemporaryDirectory(dir=a,prefix="stream-check-")))
        self.b=Path(self.enterContext(TemporaryDirectory(dir=b,prefix="stream-check-")))
        self.dest=self.b/"scanlab-merged"
        s.initialize(self.a,self.dest)
        self.enterContext(patch.dict(os.environ,{s.ROOT_ENV:str(self.dest),s.EXTRA_ENV:"512",
            s.MODE_ENV:"stream","GRAYMATTER_OTHER_RESERVE_GIB":"0","GRAYMATTER_LAYOUT":"trial-p40-gst"}))
        self.primary=s.init_primary(self.a)
        self.enterContext(patch.dict(os.environ,{s.PRIMARY_ENV:str(self.primary)}))
        self.client=private.PrivateTests()
        self.client.setUp()
        self.addCleanup(self.client.doCleanups)
        c=self.client
        d=self.primary/c.key
        c.root,c.d=self.primary,d
        self.out=out=d/"result"
        out.mkdir(parents=True)
        s.bind(out)
        self.idx=s.binding(out)/ms.INDEX
        self.fixed=np.arange(350000*3,dtype="<f4").reshape(-1,3)
        self.mobile=np.arange(123*3,dtype="<f4").reshape(-1,3)
        self.n=len(self.fixed)+len(self.mobile)
        write_ply(out/"scan.ply",self.fixed)
        write_ply(out/"mobile.ply",self.mobile)
        self.offset=runner.cloud_layout(out/"scan.ply")[1]

    def finalize(self):
        out=self.out
        merge_stream(out,self.offset,self.n,[self.mobile])
        (out/"mobile_evidence.npz").write_bytes(b"isolated unit test")
        jobs.write(out/"run.json",{"profile":"1/1","stations":[{"id":1}],"model":"test"})
        self.expected=ms.header(self.n)+self.fixed.tobytes()+self.mobile.tobytes()
        hashes={p:runner.digest(out/p) for p in ["scan.ply","mobile.ply","mobile_evidence.npz"]}
        hashes["merged.ply"]=hashlib.sha256(self.expected).hexdigest()
        jobs.write(out/"fusion.json",dict(fixed_points=len(self.fixed),mobile_points=len(self.mobile),
                                         merged_points=self.n,frames=[],sha256=hashes))
        summary={"points":len(self.fixed)}
        runner.verify_outputs(out,summary,save_display=True)
        self.assertEqual(summary["merged_index_sha256"],runner.digest(self.idx))
        jobs.write(out/"summary.json",summary)
        ids=dict(upload_sha256="a"*64,source_manifest_sha256="b"*64)
        jobs.write(self.client.d/"job.json",dict(state="working",token_sha256=jobs.token_hash(self.client.token),
                                                  expires=4102444800,**ids))
        jobs.write(out/"request.json",dict(key=self.client.key,summary_sha256=runner.digest(out/"summary.json"),**ids))
        jobs.recover(self.client.d)
        self.assertEqual(jobs.get_state(self.client.d)["state"],"done")
        self.assertEqual(list(self.idx.parent.iterdir()),[self.idx])
        self.assertFalse((out/"merged.ply").exists())

    def test_guards_and_selection(self):
        self.assertEqual(runner.storage("1/1"),self.primary)
        with patch.dict(os.environ,{s.MODE_ENV:"unknown"}),self.assertRaises(ValueError):
            s.configured()
        with patch.dict(os.environ,{s.PRIMARY_ENV:str(self.b)}),self.assertRaises(ValueError):
            runner.storage("1/1")
        phases,need=s.budget(split_tests.RAYS,16,750000000,runner.MAX_UPLOAD)
        self.assertEqual(max(phases.values()),26_552_368_960)
        self.assertGreater(need,5*s.GiB+512*s.MiB)
        for x,y in [(max(phases.values())-1,need),(max(phases.values()),need-1)]:
            with patch.object(s,"available",side_effect=[x,y]):
                self.assertFalse(jobs.storage_ready(self.primary))
        for drive in (self.a.drive,self.b.drive):
            calls=[]
            def shrinking(path):
                calls.append(Path(path).drive)
                return 0 if len(calls)>6 and calls[-1]==drive else 40*s.GiB
            with patch.object(s,"available",side_effect=shrinking),self.assertRaises(OSError):
                merge_stream(self.out,self.offset,self.n,[self.mobile])
            self.assertFalse(self.idx.parent.exists())
        with self.assertRaises(ValueError):
            merge_stream(self.out,self.offset,self.n+1,[self.mobile])
        self.assertFalse(self.idx.parent.exists())

    def test_seams_zip_restart(self):
        from . import export_run
        self.finalize()
        c=self.client
        path="/runs/"+c.key+"/merged.ply"
        with c.listen():
            self.assertEqual(c.request(path)[0],404)
            cookie=c.access()
        with c.listen(),patch.dict(os.environ,{s.MODE_ENV:"physical"}):
            self.assertEqual(c.request(path,headers=cookie)[2],self.expected)
            self.assertEqual(c.request(path,headers=cookie|{"Range":"bytes=99999999-"})[0],416)
            for pos in (0,len(ms.header(self.n))-5,ms.BLOCK-2,len(self.expected)-self.mobile.nbytes-7):
                status,h,b=c.request(path,headers=cookie|{"Range":f"bytes={pos}-{pos+37}"})
                self.assertEqual((status,b),(206,self.expected[pos:pos+38]))
                self.assertIn("merged.ply",h["Content-Disposition"])
            self.assertEqual(c.request(path,headers=cookie|{"If-Range":'"old"',"Range":"bytes=10-"})[0],200)
        out=self.out
        cloud=s.output(out,"merged.ply")
        self.assertEqual(verify_merge(out,cloud)[:2],(len(self.fixed),self.n))
        with cloud.open("rb") as f:
            f.seek(-24,2)
            self.assertEqual(f.read(),self.expected[-24:])
        # Isolate the archive writer from omitted full scan metadata.
        with patch.object(export_run,"artifacts",return_value=["scan.ply"]):
            files=export_run.entries(out)
        buf=io.BytesIO()
        export_run.stream(buf,out,files)
        with ZipFile(buf) as z:
            self.assertEqual(z.read("merged.ply"),self.expected)
            self.assertNotIn(ms.INDEX,z.namelist())

    def test_tamper_and_recovery(self):
        self.finalize()
        out=self.out
        c=self.client
        raw=self.idx.read_bytes()
        self.idx.write_bytes(raw+b" ")
        with self.assertRaises(ValueError):
            s.output(out,"merged.ply")
        self.idx.write_bytes(raw)
        with (out/"mobile.ply").open("r+b") as f:
            f.seek(-1,2)
            f.write(b"\xff")
        with c.listen():
            status,_,_=c.request("/runs/"+c.key+"/merged.ply",headers=c.access()|{"Range":f"bytes={ms.BLOCK}-"})
            self.assertEqual(status,409)
        jobs.status(c.d,"working","interrupted")
        jobs.recover(c.d)
        self.assertEqual(jobs.get_state(c.d)["state"],"failed")
        self.assertTrue(self.idx.is_file())
        with (out/"scan.ply").open("ab") as f:
            f.write(b"?")
        with self.assertRaises(ValueError):
            s.output(out,"merged.ply")
