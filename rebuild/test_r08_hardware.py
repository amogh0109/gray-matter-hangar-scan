"""Small hardware regression checks. No object or run input."""
import json
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from . import r08_hardware as hw, r08_mount as mount, r08_robot as rob


class HardwareTest(unittest.TestCase):
    def test_nominal(self):
        a = hw.validate(reversed(hw.STATION_IDS))
        self.assertEqual((a['fixed_count'], a['mobile_count'], a['sensor_count']), (15, 5, 20))
        self.assertTrue(a['simulation_eligible'])
        self.assertFalse(a['physical_ready'] or a['actuation_authorized'] or a['sensor_power_verified'])
        self.assertIsNone(a['certified_spare_w'])
        self.assertEqual(a['tool_io_shortfall_w'], 72)
        self.assertEqual(json.loads(json.dumps(a)), a)

    def test_ids(self):
        ids = hw.STATION_IDS
        for bad in (ids*2, ids[1:], ids+(2,), ids+(10,), *((i,)+ids[1:] for i in (2,10,3,True,1.0))):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                hw.validate(bad)

    def test_tampering(self):
        for key, value in [('sensor_count',19), ('physical_ready',True), ('layout_sha256','')]:
            cfg = hw.inventory()
            cfg[key] = value
            with self.subTest(key=key), patch.object(hw,'MANIFEST') as manifest:
                manifest.read_bytes.return_value = json.dumps(cfg).encode()
                with self.assertRaises(ValueError):
                    hw.validate(hw.STATION_IDS)

    def test_wrong_or_duplicate_tool(self):
        root = ET.Element('mujoco')
        body = ET.SubElement(root, 'body', name='flange')
        with self.assertRaises(ValueError):
            mount.attach(root, body)
        body.set('name', 'r08_tool0')
        mount.attach(root, body)
        with self.assertRaises(ValueError):
            mount.attach(root, body)

    def test_rigid_transform(self):
        m,d = rob.build(tool=mount.attach)
        self.assertAlmostEqual(m.body('r08_tool0').mass[0], 1.17)
        self.assertLessEqual(np.rad2deg(rob.LIMIT[-1]), 89.000001)
        for roll in (0, -89, 89):
            q = rob.STOW.copy()
            q[-1] = np.deg2rad(roll)
            rob.set_q(m,d,q)
            mj.mj_forward(m,d)
            self.assertEqual(d.ncon, 0)
            t = d.body('r08_tool0')
            for b in ('r08_flange','r08_wrist_3_link'):
                np.testing.assert_allclose(t.xpos,d.body(b).xpos,atol=1e-10)
            np.testing.assert_allclose(t.xmat,d.body('r08_wrist_3_link').xmat,atol=1e-10)
            s = d.site('mr130_optical')
            np.testing.assert_allclose(s.xmat,t.xmat,atol=1e-10)
            np.testing.assert_allclose(t.xmat.reshape(3,3).T@(s.xpos-t.xpos),
                                       [-.056,-.0945,.0405],atol=1e-10)


if __name__ == '__main__':
    unittest.main()
