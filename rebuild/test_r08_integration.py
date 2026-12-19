import unittest
import tempfile
from pathlib import Path
import numpy as np
from . import r08_plan as nav
from . import r08_drive as drive
from .r08_hardware import validate
from .r08_fixed import header
from .r08_capture import IDS,digest
from . import merged_stream


class Contract(unittest.TestCase):
    def test_roster_and_mount(self):
        conf=validate(IDS)
        self.assertEqual(conf['sensor_count'],20)
        self.assertFalse(conf['actuation_authorized'])
        with self.assertRaises(ValueError):
            validate([*IDS,2])
        np.testing.assert_allclose(nav.TOOL_T_OPTICAL[:3,3],[-.056,-.0945,.0405])

    def test_no_return_and_replan(self):
        points=np.array([[2.,0.,10.],[2.,0.,1.]])
        clear=np.zeros(nav.SHAPE,bool)
        clear[20:-20,20:-20]=True
        data=dict(occupied=np.zeros_like(clear),clear=clear,rows=[89,36],
                  landmarks=points,xyz=points,views=[1,2],priority=np.array([10.,1.]))
        mission=nav.Mission(data)
        pose=np.zeros(3)
        first=mission.choose(pose)
        self.assertEqual(first['row'],36)
        self.assertFalse(mission.observe(pose,np.empty((0,3))))
        self.assertFalse(mission.occupied.any())
        mission.feedback(first,dict(accepted=False,reason='test rejection'),[])
        second=mission.choose(pose)
        self.assertLess(np.cos(first['yaw']-second['yaw']),.80)
        self.assertFalse(mission.done.any())
        with self.assertRaises(ValueError):
            mission.feedback(second,dict(accepted=True,points=3),np.empty((2,3)))
        self.assertEqual(mission.feedback(second,dict(accepted=True,points=3),
                         np.array([[2.,0.,1.],[2.,.001,1.],[2.001,.002,1.]])),1)
        self.assertIsNone(mission.choose(pose))
        clear[:]=False
        self.assertIsNone(nav.Mission(data).choose(pose))

    def test_stream_and_tamper(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            fusion=dict(fixed_points=3,mobile_points=1,merged_points=4,sha256={})
            rows=np.arange(12,dtype='<f4').reshape(4,3)
            for name,p in [('scan.ply',rows[:3]),('mobile.ply',rows[3:])]:
                (root/name).write_bytes(header(len(p))+p.tobytes())
                fusion['sha256'][name]=digest(root/name)
            for name in ('motion.json','fusion.json','run.json','mobile-physics-seating.json'):
                (root/name).write_bytes(b'{}')
            drive.seal(root,fusion)
            stream=merged_stream.load(root,root/merged_stream.INDEX)
            with stream.open() as f:
                self.assertEqual(f.read(),merged_stream.header(4)+rows.tobytes())
            (root/'mobile.ply').write_bytes(header(1)+rows[1].tobytes())
            with self.assertRaises(OSError),stream.open() as f:
                f.read()

if __name__=='__main__':
    unittest.main()
