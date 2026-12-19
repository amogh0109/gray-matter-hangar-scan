"""Fast full-grid contract tests. No production acquisition or scoring."""
import unittest
import numpy as np
from .native_stream import required_bytes
from .native import EVIDENCE
from .verify_bundle import validate_support_mask

class FullGrid(unittest.TestCase):
    def test_unsigned_limits(self):
        self.assertEqual(EVIDENCE.itemsize,8)
        self.assertEqual(required_bytes(80000*34000,16)+4*1024**3,29040359936)
        with self.assertRaises(ValueError):
            required_bytes(2**32+1,16)
        with self.assertRaises(ValueError):
            required_bytes(100,17)

    def test_phase_storage(self):
        from .native import MIN_FREE
        from .native_stream import disk_limit,phase_bytes
        rays=80555*32446
        for cap in (600000000,703240006,900000000):
            budget=phase_bytes(rays,16,cap=cap)
            self.assertGreaterEqual(budget["acquire"],4*rays+8*cap)
            self.assertGreaterEqual(budget["stitch"],28*cap)
            self.assertGreaterEqual(budget["drive"],32*cap+4*1024**3)
            admission=max(budget.values())+MIN_FREE
            self.assertEqual(disk_limit(admission,rays,16),cap)
            if cap==600000000:
                with self.assertRaises(OSError):
                    disk_limit(admission-1,rays,16)
            else:
                self.assertLess(disk_limit(admission-1,rays,16),cap)

    def test_live_bits(self):
        ids=[*range(1,10),*range(11,18)]
        self.assertEqual(validate_support_mask(np.array([511,0x1fc00],np.uint32),ids),0x1fdff)
        with self.assertRaises(ValueError):
            validate_support_mask(np.array([65535],np.uint32),ids)
        with self.assertRaises(ValueError):
            validate_support_mask(np.array([0],np.uint16),ids)
        self.assertEqual(validate_support_mask(np.array([511],np.uint16),range(1,10)),511)

    def test_device_indices(self):
        from .native_sensor import wp,DEVICE,index_check
        for first,rows in ((0,17067),(2**31-2,34000),(80000*34000-4,34000),(2**32-4,34000)):
            out=wp.empty(12,dtype=wp.uint32,device=DEVICE)
            wp.launch(index_check,dim=4,inputs=[wp.int64(first),rows,out],device=DEVICE)
            result=out.numpy().reshape(-1,3)
            for k,(c,r,idx) in enumerate(result):
                self.assertEqual((int(c),int(r)),divmod(first+k,rows))
                self.assertEqual(int(idx),first+k)


    def test_engineering_profile(self):
        from .p40_trial import settings
        from .native_stream import disk_limit
        from .native import MIN_FREE
        from .display import meshes,p40_guide
        cfg,(az,el),meta=settings()
        self.assertEqual(len(az)*len(el),2613687530)
        self.assertEqual((az.dtype,el.dtype),(np.float64,np.float64))
        self.assertGreater(np.rad2deg(el[0]),-55.)
        self.assertLess(np.rad2deg(el[-1]),90.)
        self.assertLess(az[-1],2*np.pi)
        self.assertEqual(meta["stride"],1)
        self.assertLess(meta["peak_energy_bound_wh"],cfg["power"]["capacity_wh"])
        self.assertLess(meta["rate_assumption_sps"],cfg["max_points_s"])
        need=required_bytes(len(az)*len(el),16,cap=900000000)+MIN_FREE
        self.assertEqual(disk_limit(need,len(az)*len(el),16),900000000)
        with self.assertRaises(OSError):
            disk_limit(need-13_000_000_000,len(az)*len(el),16)
        self.assertEqual(len(meshes("p40")),8)
        self.assertAlmostEqual(np.min(np.asarray(p40_guide())[:,:,2]),np.sin(np.deg2rad(-55)))

    def test_bounded_preview_read(self):
        from tempfile import TemporaryDirectory
        from pathlib import Path
        from .mobile_scan import write_ply
        from .runner import read_cloud
        with TemporaryDirectory() as d:
            f=Path(d)/"tiny.ply"
            a=np.arange(500013*3,dtype="<f4").reshape(-1,3)
            write_ply(f,a)
            n,s=read_cloud(f,limit=50002)
            self.assertEqual(n,len(a))
            np.testing.assert_array_equal(a[::10],s)

    def test_gst_is_opt_in(self):
        from unittest.mock import patch
        from . import native,p40_trial,scene_layout,runner
        from .mobile_physics import GST_LAYOUTS
        self.assertEqual(set(GST_LAYOUTS),set(p40_trial.SUPPORTED))
        for label in ("trial-p40",*p40_trial.SUPPORTED):
            with patch("rebuild.scene_layout.name",return_value=label):
                cfg,grid,details=native.sensor_settings()
                scan=dict(profile="1/1",stations=scene_layout.stations(),layout=label)
                gst=label in p40_trial.SUPPORTED
                self.assertEqual("physics-seating.json" in runner.artifacts(scan),gst)
                self.assertEqual("support_check" in details,gst)
                self.assertEqual(len(p40_trial.provider(label).head_meshes()),26 if gst else 8)
                self.assertEqual(details["rays_per_station"],2613687530)
                self.assertEqual(cfg["range_m"],[.4,120.])
        with self.assertRaises(ValueError):
            p40_trial.provider("trial-p40-unsupported")
        with patch.dict("os.environ",{"GRAYMATTER_CUDA_BUFFERS":"3"}):
            with self.assertRaises(ValueError):
                native.buffer_count()

    def test_p40_replay_loads_only_its_own_mesh(self):
        from unittest.mock import patch
        from .desktop import Inspector
        from .display import guides
        from .web import ALLOWED
        from types import SimpleNamespace
        ui=SimpleNamespace(models={},layout=guides())
        self.assertEqual(len(ui.layout["acquisition"]),48)
        self.assertEqual(len(ui.layout["wheels"]),4)
        with patch("rebuild.desktop.compile_model",side_effect=lambda k:k) as render:
            for layout in ["trial-p40","trial-p40-gst","trial-p40-gst-multi"]:
                Inspector.instrument(ui,True,layout)
                self.assertEqual(ui.station_model,"p40" if layout=="trial-p40" else "p40-gst")
            self.assertEqual([c.args[0] for c in render.call_args_list],["p40","p40-gst"])
        for f in ("physics-seating.json","mobile-physics-seating.json","timing.json","bundle.zip"):
            self.assertIsNotNone(ALLOWED.fullmatch("/runs/"+"a"*24+"/"+f))
