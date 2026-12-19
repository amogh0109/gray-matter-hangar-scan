"""Use only a small measured MuJoCo target to exercise both fusion and offline verification."""
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from . import stream_eval
from .stream_provenance import camera_identity,mobile
from rebuild.mobile_scan import MobileScanner,write_ply
from rebuild.mobile_scan_envelope_tests import SCAN,target
from rebuild.mobile_scan_replay import replay,optical_record,same_pixels
from rebuild.mobile_scan_sensor import Exposure,from_report,pixels
from rebuild.mobile_scan_registration import deproject


class Capture(unittest.TestCase):
    def test_capture_and_replay(self):
        self.enterContext(patch.dict(os.environ,GMR_D435_CPU='1'))
        tmp=Path(self.enterContext(tempfile.TemporaryDirectory()))
        out=tmp/'fixture'
        out.mkdir()
        (out/'run.json').write_text(json.dumps(dict(SCAN,stations=[],profile='1/1')))
        model,data=target(1.,size=.055)
        # A real preceding exposure supplies the small test index. No scoring or synthetic XYZ.
        raw=Exposure(model,data,seed=1178,sensor=from_report(SCAN)).full()
        write_ply(out/'scan.ply',deproject(pixels(1)[raw>0],raw[raw>0]))
        scanner=MobileScanner(model,data,out)
        self.assertIsNone(scanner.capture(0.,[0.,0.,0.]))
        frame=scanner.capture(.4,[.01,-.005,.001],force=True)
        self.assertNotIn('depth_losses',frame)
        self.assertNotIn('projector_excluded',frame)
        self.assertGreater(frame['added'],0)
        result=scanner.close()
        from rebuild.mission_report import check_depth
        current=dict(SCAN,profile='1/1')
        summary={}
        self.assertEqual(check_depth(current,result,summary),result['sensor_config'])
        self.assertEqual(summary['sensor_config_sha256'],result['sensor_config_sha256'])
        with self.assertRaises(ValueError):
            check_depth(dict(current,profile='preview'),result,{})
        self.assertEqual(result['depth_noise_profile'],SCAN['depth_noise_profile'])
        self.assertEqual(result['sensor_config'],from_report(SCAN,replay=True))
        source=[dict(file='mobile.ply')]
        self.assertEqual(mobile(out,source,result),(frame['added'],1))
        frozen=tmp/'copy'
        replay(out,frozen,filter_depth=True)
        new=json.loads((frozen/'fusion.json').read_bytes())
        self.assertEqual(mobile(frozen,source,new),(frame['added'],1))
        self.assertEqual(result['sha256'],new['sha256'])
        self.assertEqual(result['frames'][0]['depth_losses'],new['frames'][0]['depth_losses'])
        self.assertEqual(new['sensor_config'],result['sensor_config'])
        locked=tmp/'same-pixels'
        same_pixels(out,locked)
        unchanged=json.loads((locked/'fusion.json').read_bytes())
        self.assertEqual(unchanged['sensor_config_sha256'],result['sensor_config_sha256'])
        self.assertEqual(unchanged['sha256'],result['sha256'])
        self.assertEqual(mobile(locked,source,unchanged),(frame['added'],1))
        broken=dict(result,sensor_config=dict(result['sensor_config'],dropout=.03))
        with self.assertRaises(ValueError):
            optical_record(scanner,broken,result['frames'][0],{})
        with self.assertRaises(ValueError):
            camera_identity(out,broken)
        bad=json.loads(json.dumps(result))
        bad['frames'][0]['depth_losses']['stochastic']+=1
        with self.assertRaises(ValueError):
            camera_identity(out,bad)
        (out/'run.json').write_text(json.dumps(dict(stations=[],mobile_profile=SCAN['mobile_profile'])))
        with self.assertRaises(ValueError):
            camera_identity(out,result)
        with self.assertRaises(ValueError):
            optical_record(MobileScanner(None,None,out),result,result['frames'][0],{})
        print('measured raw / foreground / retained',frame['valid'],frame['foreground'],frame['added'])
