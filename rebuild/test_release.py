"""Bounded release checks. No new survey, independent scores or reference meshes."""
import ast
from pathlib import Path
import struct
import unittest
from tempfile import TemporaryDirectory

from .runner import HERE,digest
from .planning_gate import planner_metadata
from .verify_bundle import verify_trace


class Release(unittest.TestCase):
    def test_selected_profile(self):
        import json
        from .mobile_profiles import describe
        from .runner import SAFETY,REFERENCE,validate_mobile,mobile_settings,record_profile,read_json
        self.assertEqual(mobile_settings(REFERENCE)["variant"],"D435")
        self.assertEqual(mobile_settings(SAFETY)["variant"],"D435f")
        validate_mobile({}, {})
        with TemporaryDirectory() as tmp:
            folder=Path(tmp)
            (folder/"run.json").write_text('{"profile":"1/1"}')
            record_profile(folder,SAFETY)
            with self.assertRaises(ValueError):
                record_profile(folder,REFERENCE)
            scan=read_json(folder/"run.json")
            report=dict(mobile_profile=SAFETY,mobile_hardware=describe(SAFETY))
            validate_mobile(scan,json.loads(json.dumps(report)))
            report["mobile_hardware"]["filter_mesh"]["faces"].pop()
            with self.assertRaises(ValueError):
                validate_mobile(scan,report)

    def test_initial_plan_inputs(self):
        scan=dict(native_seed=9,layout="trial-p40-gst",model="Leica ScanStation P40",
                  collisions=[1],stations=[dict(id=1,xyz=[1,2,3],points=25,planeRmsM=.003,
                                               original_pose=[10,20,30])],
                  acquisition=dict(noise={},fixture_margin_m=.01,seed=7))
        view=planner_metadata(scan)
        self.assertEqual(set(view),{"stations","acquisition","model"})
        self.assertEqual(set(view["stations"][0]),{"id","xyz","points","planeRmsM"})
        self.assertEqual(set(view["acquisition"]),{"noise","fixture_margin_m"})

    def test_control_and_estimation_inputs(self):
        for name in ("engine_registration","mobile_gaps","mobile_clearance","mobile_explore",
                     "mobile_scan","mobile_scan_registration","mobile_scan_refine",
                     "mobile_scan_windows","mobile_scan_continuity","mobile_scan_bundle"):
            tree=ast.parse((HERE/(name+".py")).read_text(encoding="utf8"))
            for node in ast.walk(tree):
                if isinstance(node,ast.Attribute):
                    self.assertNotIn(node.attr,("xpos","qpos","xmat","geom","mesh","body","mesh_vert",
                                                "geom_xpos","sensordata","mj_multiRay"),name)
                if isinstance(node,ast.ImportFrom):
                    self.assertNotIn(node.module,("mobile_physics","engine_scene","scene_layout",
                                                   "mobile_sweep","evaluate","stream_eval"),name)
                if isinstance(node,ast.Constant) and isinstance(node.value,str):
                    self.assertNotIn(node.value,("native_seed","mobile-physics-motion.bin","trajectory",
                                                   "b787_10.stl","merged_score"),name)

    def test_live_handoff(self):
        tree=ast.parse((HERE/"mobile_physics.py").read_text(encoding="utf8"))
        drive=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=="drive")
        calls=[]
        for n in ast.walk(drive):
            if not isinstance(n,ast.Call):
                continue
            name=ast.unparse(n.func)
            if name.startswith("explorer.") or name in ("hooks.capture","launch_alignment"):
                calls.append(name)
                for expr in [*n.args,*n.keywords]:
                    # The end-of-run log may record the clock alone.
                    if (name=="explorer.log[-1].update" and isinstance(expr,ast.keyword)
                            and expr.arg=="ended" and ast.unparse(expr.value)=="round(float(d.time), 4)"):
                        continue
                    for ref in ast.walk(expr):
                        if isinstance(ref,ast.Name):
                            self.assertNotIn(ref.id,("m","d","record","body","prior","report",
                                                     "guard","evidence","motion_file"),name)
        self.assertTrue({"explorer.choose","explorer.map.observe","launch_alignment","hooks.capture"}<=set(calls))

    def test_motion_trace(self):
        with TemporaryDirectory() as t:
            out=Path(t)
            path=out/"mobile-physics-motion.bin"
            row=struct.Struct("<9dB")
            def data(end):
                return row.pack(0,*[0]*7,0,0)+row.pack(end,*[0]*7,.2,1)
            path.write_bytes(data(.005))
            trace=dict(file=path.name,format=row.format,rows=2,sha256=digest(path))
            report=dict(sweep=dict(trace=trace,intervals=1),duration_s=.005)
            self.assertEqual(verify_trace(out,report)["codes"],[1,1,0,0,0])
            path.write_bytes(data(.01))
            with self.assertRaises(AssertionError):
                verify_trace(out,report)
            trace["sha256"]=digest(path)
            with self.assertRaises(AssertionError):
                verify_trace(out,report)
