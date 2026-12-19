"""Isolated synthetic parser fixtures only. No measured battery data or review pins."""
from datetime import date
import hashlib
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from . import energy, energy_evidence as ev


class EvidenceTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.m = json.loads(ev.TEMPLATE.read_bytes())
        self.m.update(kind="fixture", organization="fixture", operator="test", report_id="fixture",
                      calibration_id="fixture", calibrated_on="2025-01-01", calibration_expires="2025-02-01",
                      charge_start_utc="2025-01-10T10:00:00Z", loaded_start_utc="2025-01-10T10:03:00Z",
                      load_configuration="fixture", ambient_c=20, cutoff_soc=.1, max_gap_s=1,
                      min_v=42, max_v=54, max_charge_a=5, max_load_a=5,
                      meter_charge_ah=3/3600, meter_load_ah=4/3600, tolerance_ah=.00001, minimum_cycle_ah=.0005,
                      duty_trace_sha256=hashlib.sha256(b"fixture").hexdigest(), duty_duration_s=1)
        self.m["equipment"]={k:"fixture-"+k for k in self.m["equipment"]}
        self.files={"report.pdf":b"%PDF-fixture\n%%EOF",
                    "charge.csv":(ev.HEADER+"\n0,48,2,.1,1,1,1,fixture-pack_serial,1,fixture-charger_serial,50,3\n"
                                  "1,48,2,.5,1,1,1,fixture-pack_serial,1,fixture-charger_serial,50,3\n"
                                  "2,48,0,1,4,1,1,fixture-pack_serial,1,fixture-charger_serial,50,0\n").encode(),
                    "loaded.csv":(ev.HEADER+"\n0,48,-2,1,2,1,1,fixture-pack_serial,0,,0,0\n"
                                  "1,48,-2,.5,2,1,1,fixture-pack_serial,0,,0,0\n"
                                  "2,48,-2,.1,2,1,1,fixture-pack_serial,0,,0,0\n").encode()}
        self.write()

    def write(self):
        for name, data in self.files.items():
            (self.folder/name).write_bytes(data)
            self.m["sha256"][name]=hashlib.sha256(data).hexdigest()
        raw=json.dumps(self.m).encode()
        (self.folder/"manifest.json").write_bytes(raw)
        return hashlib.sha256(raw).hexdigest()

    def test_fixture_arithmetic_only(self):
        r=ev._parse(self.folder,fixture=True)
        self.assertEqual(r["charge"]["duration_s"],2)
        self.assertAlmostEqual(r["charge"]["terminal_input_wh"],144/3600)
        self.assertAlmostEqual(r["loaded"]["terminal_output_wh"],192/3600)
        self.assertAlmostEqual(r["loaded"]["duty_wh"],96/3600)
        with self.assertRaises(ValueError):
            ev.inspect(self.folder)
        with self.assertRaises(ValueError):
            ev._parse(self.folder,fixture=True,pin={})

    def test_identity_and_bounds(self):
        for key, bad in [("mobile_profile","rbkairos"),("camera_article","D435"),("sku","other"),
                         ("nominal_ah",30),("nominal_v",24),("equipment",{}),("operator",""),
                         ("report_id",None),("calibration_expires","2024-12-31"),
                         ("loaded_start_utc",self.m["charge_start_utc"]),("duty_duration_s",.5),
                         ("max_gap_s",.8),("max_gap_s",100),("meter_load_ah",10),("minimum_cycle_ah",1),
                         ("cutoff_soc",.2),("max_charge_a",1),("max_load_a",float('nan')),
                         ("duty_trace_sha256","unverified")]:
            with self.subTest(key=key,bad=bad),patch.dict(self.m,{key:bad}):
                self.write()
                with self.assertRaises(ValueError):
                    ev._parse(self.folder,fixture=True)

    def test_tamper_and_duplicate_keys(self):
        (self.folder/"loaded.csv").write_bytes(self.files["loaded.csv"]+b" ")
        with self.assertRaisesRegex(ValueError,"Digest"):
            ev._parse(self.folder,fixture=True)
        self.write()
        manifest=self.folder/"manifest.json"
        manifest.write_bytes(b'{"kind":"fixture",'+manifest.read_bytes()[1:])
        with self.assertRaisesRegex(ValueError,"Duplicate"):
            ev._parse(self.folder,fixture=True)
        manifest.write_bytes(b"x"*16385)
        with self.assertRaisesRegex(ValueError,"oversized"):
            ev._parse(self.folder,fixture=True)

    def test_inconsistent_signals_even_with_matching_file_hashes(self):
        for name, old, new in [
            ("charge.csv",b"fixture-charger_serial",b"incorrect"),
            ("charge.csv",b",50,3",b",50,0"),
            ("charge.csv",b",1,4,1,1",b",.8,1,1,1"),
            ("charge.csv",b",1,fixture-charger",b",0,fixture-charger"),
            ("loaded.csv",b"fixture-pack_serial",b"other"),
            ("loaded.csv",b",2,1,1,",b",2,2,1,"),
            ("loaded.csv",b",2,1,1,",b",2,1,0,"),
            ("loaded.csv",b",-2,",b",2,"),
            ("loaded.csv",b",-2,",b",NaN,"),
            ("loaded.csv",b",.1,2",b",.9,2"),
            ("loaded.csv",b",.1,2",b",.2,2")]:
            with self.subTest(name=name,bad=new),patch.dict(self.files,{name:self.files[name].replace(old,new)}):
                self.write()
                with self.assertRaises(ValueError):
                    ev._parse(self.folder,fixture=True)
        self.files["loaded.csv"]=self.files["loaded.csv"].rsplit(b"\n",2)[0]
        self.write()
        with self.assertRaises(ValueError):
            ev._parse(self.folder,fixture=True)

    def test_pin_and_approval_hold(self):
        cfg,p40=energy._inputs()
        self.assertIsNone(ev.load_reviewed(dict(cfg,reviewed_bundle=None),self.folder))
        for pin in ({}, {"manifest_sha256":"../"}, {"manifest_sha256":"0"*64}):
            with patch.object(energy,"_inputs",return_value=(dict(cfg,reviewed_bundle=pin),p40)):
                r=energy.preflight()
                self.assertEqual(r["status"],"HOLD_FAILED")
                self.assertFalse(r["dispatch_allowed"] or r["rule3_verified"] or r["actuation_authorized"])

    def test_claimed_measurement_cannot_self_certify(self):
        # Deliberately attempt to relabel untrusted bytes. Never install or approve.
        self.m["kind"]="measured"
        digest=self.write()
        claim=dict(manifest_sha256=digest,equipment=self.m["equipment"],reviewed_by=self.m["operator"],
                   reviewed_on=date.today().isoformat())
        for bad in [claim,dict(claim,reviewed_by="other",manifest_sha256="0"*64),
                    dict(claim,reviewed_by="other",equipment=dict(claim["equipment"],pack_model="other"))]:
            with self.assertRaisesRegex(ValueError,"independent review"):
                ev._parse(self.folder,pin=bad)

    @unittest.skipUnless(os.getenv("GMR_ENERGY_RUN"),"Optional real timing receipt")
    def test_unreviewed_overlay_is_diagnostic_only(self):
        samples=[dict(t=t, voltage=48, current=-1, power_supply_health=1, power_supply_status=2,
                      present=True, serial_number="fixture") for t in (0,1523.7)]
        r=energy.audit(os.environ["GMR_ENERGY_RUN"],initial={"rover":dict(duty_samples=samples,max_gap_s=1524)})
        self.assertIn("Unreviewed",r["trace"]["bms"]["provenance"])
        self.assertEqual(r["status"],"HOLD_UNVERIFIED")
        self.assertEqual(r["checks"]["rover_duty_energy"],"unknown")
        self.assertIsNone(r["devices"]["rover"]["measured_wh"])
        self.assertFalse(r["dispatch_allowed"] or r["actuation_authorized"])
