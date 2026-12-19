"""Offline only. The extra mass check isolates linear inertia, not a physical cargo design."""
import os
from pathlib import Path
import unittest
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from .energy import audit
from .energy_mission import elapsed_budget, motion_check
from .mobile_profiles import SAFETY
from .mobile_rig import CONFIG, DT, ACCEL, BASE, add_robot, xml


class Inertia(unittest.TestCase):
    def test_single_axis_load_sensitivity(self):
        root = ET.fromstring('<mujoco/>')
        ET.SubElement(root,"option",timestep=str(DT),integrator="implicitfast")
        add_robot(root,[0,0],driven=True,mobile_profile=SAFETY)
        m = mj.MjModel.from_xml_string(xml(root))
        self.assertAlmostEqual(mj.mj_getTotalmass(m), CONFIG["mass_kg"])
        body = m.body(BASE)
        initial = float(body.mass[0])
        for extra in (0,CONFIG["payload_kg"]):
            body.mass[0] = initial+extra
            d = mj.MjData(m)
            mj.mj_setConst(m,d)
            # One 10-Hz forward command increment from rest. No scene, path,
            # external forces, extra geometry or estimated torsional inertia.
            d.ctrl[0] = ACCEL/CONFIG["test_only"]["sense_hz"]
            mj.mj_step(m,d)
            self.assertAlmostEqual(d.qvel[0]/DT,m.actuator_forcerange[0,1]/(CONFIG["mass_kg"]+extra))
            self.assertEqual(bool(d.qvel[0]/DT < ACCEL),bool(extra))


@unittest.skipUnless(os.environ.get("GMR_ENERGY_RUN"),"Requires archived Safety receipt")
class Mission(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.out = Path(os.environ["GMR_ENERGY_RUN"])
        cls.report = audit(cls.out)

    def test_first_mission(self):
        r = elapsed_budget(self.report)
        self.assertFalse(r["eligible_for_dispatch"])
        for name, scenario in r["scenarios"].items():
            self.assertFalse(scenario["exceeds"])
            self.assertEqual(len(scenario["devices"]),17)
            for key,row in scenario["devices"].items():
                self.assertIsNone(row["soc"])
                self.assertEqual(row["charge_credit_s"],0)
                remaining = ((41676.3,16554) if name=="own_stage" else (38430.3,15030.3))
                self.assertEqual(row["after_first_s"],remaining[key!="rover"])

    def test_no_refill(self):
        r = elapsed_budget(self.report,7)
        self.assertEqual(r["scenarios"]["own_stage"]["first_exceedance"],7)
        self.assertEqual(r["scenarios"]["both_stages"]["first_exceedance"],5)
        self.assertEqual(r["per_head_scan_only"]["maximum"]["first_nominal_exceedance"],3)
        self.assertEqual(r["per_head_scan_only"]["typical"]["first_nominal_exceedance"],4)
        self.assertIsNone(r["rover_duty_wh"])
        with self.assertRaises(ValueError):
            elapsed_budget(self.report,0)
        with self.assertRaises(ValueError):
            elapsed_budget(dict(self.report,trace=None))

    def test_motion_integrity(self):
        r = motion_check(self.out,self.report)
        self.assertEqual(r["intervals"],304740)
        self.assertLessEqual(r["peak_wheel_rad_s2"],10+1e-6)
        self.assertFalse(any(r["vendor_simulation_only"].values()))
        self.assertEqual(r["above_catalog_speed_steps"],0)
        self.assertGreater(r["above_test_planar_slew_steps"],0)
        self.assertGreater(r["above_test_yaw_slew_steps"],0)
        self.assertTrue(np.isclose(r["peak_planar_m_s"],CONFIG["test_only"]["speed_m_s"]))


if __name__ == "__main__":
    unittest.main()
