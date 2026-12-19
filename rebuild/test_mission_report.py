"""Small measured camera bench and receipt checks. No survey or scoring."""
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch
import json
import os

from . import runner, mission_report as mission
from .mobile_scan_envelope import VERSION
from .mobile_scan_envelope_tests import target


class MissionTests(TestCase):
    def test_modes(self):
        self.assertEqual(runner.mobile_settings(runner.SAFETY)["range_m"],[.30,3])
        self.assertEqual(runner.mobile_settings(runner.SAFETY,VERSION)["range_m"],[.28,3])
        for key,mode in ((runner.REFERENCE,VERSION),(runner.SAFETY,None),(runner.SAFETY,"future")):
            with self.assertRaises(ValueError):
                runner.mobile_settings(key,mode)

    def test_delay_guard(self):
        with patch.dict(os.environ,GRAYMATTER_SAFETY_TRIAL="0",GRAYMATTER_POWERED_DELAY_S="3"):
            with mission.powered_trial(VERSION,2.5):
                budget=runner.energy_preflight()["mission_budget"]
                self.assertEqual(budget["known_powered_delay_s"],5.5)
                self.assertEqual(budget["automatic_charge_credit_wh"],0)
                self.assertFalse(budget["actuation_authorized"])
            with self.assertRaises(ValueError),mission.powered_trial(VERSION,50000.):
                runner.energy_preflight()
            self.assertEqual(os.environ["GRAYMATTER_POWERED_DELAY_S"],"3")
            self.assertEqual(os.environ["GRAYMATTER_SAFETY_TRIAL"],"0")

    def test_native_depth_receipt(self):
        from .mobile_scan import MobileScanner,write_ply
        with TemporaryDirectory() as tmp,patch.dict(os.environ,GMR_D435_CPU="1"):
            out=Path(tmp)
            write_ply(out/"scan.ply")
            (out/"run.json").write_text(json.dumps(dict(profile="1/1",stations=[])))
            runner.record_profile(out,runner.SAFETY,VERSION)
            scan=runner.read_json(out/"run.json")
            model,data=target(1.2,size=.20)
            scanner=MobileScanner(model,data,out)
            observation=scanner.capture(2.,[.01,.002,0.],force=True)
            self.assertNotIn("depth_losses",observation)
            scanner.close()
            fusion=runner.read_json(out/"fusion.json")
            summary=dict(points=0)
            runner.verify_outputs(out,summary,save_display=True)
            self.assertEqual(summary["depth_noise_profile"],VERSION)
            self.assertGreater(fusion["frames"][0]["valid"],0)
            self.assertEqual(summary["sensor_config_sha256"],fusion["sensor_config_sha256"])
            for change in (dict(range_m=[.30,3]),dict(sensor_config_sha256="x"),
                           dict(depth_noise_profile="legacy"),dict(sigma_floor_m=0.)):
                with self.assertRaises(ValueError):
                    mission.check_depth(scan,dict(fusion,**change),{})
            fusion["frames"][0]["depth_losses"]["stochastic"]+=1
            with self.assertRaises(ValueError):
                mission.check_depth(scan,fusion,{})
