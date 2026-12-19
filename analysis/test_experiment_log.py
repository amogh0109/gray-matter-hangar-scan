import json
import tempfile
import unittest
from pathlib import Path
from experiment_log import capture


class TestExperimentLog(unittest.TestCase):
    def test_append_preserves_prior_metrics(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            log = root/'EXPERIMENTS.md'
            log.write_text('Prior research\n',encoding='utf-8')
            sample = dict(samples=1000,hits3=100,hits100=900,
                          stations=[dict(points=8,accepted=5,rms=2)])
            old = capture('First run',sample,root=root)
            sample['hits3'] = 200
            new = capture('Second run',sample,root=root)
            text = log.read_text(encoding='utf-8')
            self.assertTrue(text.startswith('Prior research'))
            self.assertLess(text.index('10.0000%'),text.index('20.0000%'))
            for path,hits in [(old,100),(new,200)]:
                self.assertIn(path.name,text)
                saved = json.loads(path.read_text(encoding='utf-8'))
                self.assertEqual(saved['report']['hits3'],hits)
                self.assertEqual(saved['summary']['dropped'],3)
