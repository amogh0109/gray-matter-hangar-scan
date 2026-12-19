"""Small evidence-gate tests. Illustrative numbers are test inputs only."""
import json
import hashlib
import os
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
import unittest

from .energy import audit, battery_trace, charge_update, measured_duty, preflight, reserve_check


def sample(t, current, status, serial='fixture'):
    return dict(t=t,current=current,power_supply_status=status,voltage=10.,
                serial_number=serial,present=True,power_supply_health=1)


class EnergyTests(unittest.TestCase):
    def test_nominal_power_and_parallel_schedule(self):
        report=preflight()
        self.assertEqual(report['status'],'HOLD_UNVERIFIED')
        self.assertTrue(report['engineering_simulation_only'])
        self.assertFalse(report['rule3_verified'] or report['dispatch_allowed'] or report['actuation_authorized'])
        self.assertEqual(report['checks']['reserve'],'unknown')
        heads=[x for x in report['devices'] if x.startswith('S')]
        self.assertEqual(len(heads),16)
        self.assertNotIn('S10',heads)
        self.assertEqual(report['timeline'][0]['schedule_s'],3246)
        self.assertEqual(report['timeline'][0]['typical_scan_wh'],865.6)
        self.assertAlmostEqual(report['timeline'][0]['maximum_power_scan_wh'],1370.5333333333)
        self.assertEqual(report['devices']['S01']['nominal_wh'],171.68)
        self.assertEqual(report['charging']['schedule_s_by_pack_count']['2'],14400)
        self.assertEqual(report['charging']['schedule_s_by_pack_count']['3'],28800)
        self.assertIsNone(report['charging']['rover_charge_s'])
        self.assertEqual(sum(d.get('parent')=='rover' for d in report['devices'].values()),4)
        self.assertEqual(report['devices']['rover']['nominal_wh'],2784)
        json.dumps(report,allow_nan=False)

    def test_first_mission_and_unattended_repeat(self):
        # Synthetic initial readings exercise code paths only.
        initial={k:dict(available_wh=150.,remaining_wh=90.,reserve_wh=10.,docked=False)
                 for k,v in preflight()['devices'].items() if 'nominal_wh' in v}
        first=preflight(initial=initial)
        self.assertEqual(first['checks']['reserve'],'pass')
        self.assertFalse(first['dispatch_allowed'])  # charge and real telemetry unknown
        repeat=preflight(initial=initial,missions=3)
        self.assertEqual(len(repeat['missions']),2)
        self.assertEqual(repeat['status'],'HOLD_FAILED')
        self.assertEqual(repeat['missions'][1]['checks']['S01']['status'],'HOLD_RESERVE')
        self.assertEqual(repeat['missions'][1]['checks']['rover']['available_wh'],60.)
        self.assertEqual(initial['S01']['available_wh'],150.)
        initial['S01'].update(available_wh=15.,docked=True)
        report=preflight(initial=initial)
        check=report['missions'][0]['checks']['S01']
        self.assertEqual(check['charge_wait_s'],14400)
        self.assertFalse(check['dispatch_allowed'])
        self.assertEqual(report['charging']['automatic_credit_wh'],0)

    def test_low_or_missing(self):
        for bad in (float('nan'),float('inf'),None,-1,True):
            self.assertEqual(reserve_check(bad,1,1)['status'],'HOLD_UNVERIFIED')
        self.assertEqual(reserve_check(1,1,1)['status'],'HOLD_RESERVE')
        self.assertEqual(reserve_check(1,1,1,docked=True)['status'],'HOLD_CHARGE_UNKNOWN')
        self.assertEqual(reserve_check(1,1,1,docked=True,charge_s=10)['status'],'AWAIT_CHARGE_CONFIRMATION')
        self.assertEqual(reserve_check(2,1,1)['status'],'READY')

    def test_measured_charge_cycle(self):
        log=[sample(0,1,1),sample(1,1,1)]
        kw=dict(max_gap_s=1,serial_number='fixture',reserve_wh=1,remaining_wh=2,available_wh=4)
        self.assertFalse(charge_update(log,now_s=1,docked=True,**kw)['dispatch_allowed'])
        self.assertFalse(charge_update(log,now_s=1,docked=False,**kw)['dispatch_allowed'])
        log.append(sample(2,0,4))
        full=charge_update(log,now_s=2,docked=True,**kw)
        self.assertEqual(full['status'],'VERIFY_UNDOCK')
        self.assertEqual(full['telemetry']['observed_charge_to_full_s'],2.)
        self.assertAlmostEqual(full['telemetry']['terminal_input_wh'],15./3600)
        log.append(sample(3,-1,2))
        self.assertTrue(charge_update(log,now_s=3,docked=False,**kw)['dispatch_allowed'])
        self.assertFalse(charge_update(log,now_s=7,docked=False,**kw)['dispatch_allowed'])
        log[-1]['serial_number']='other'
        self.assertFalse(charge_update(log,now_s=3,docked=False,**kw)['dispatch_allowed'])

    def test_invalid_telemetry(self):
        for extra in (dict(present=False),dict(power_supply_health=2),dict(t=9),
                      dict(current=float('nan')),dict(power_supply_status=1)):
            with self.assertRaises(ValueError):
                battery_trace([sample(0,-1,2),dict(sample(1,-1,2),**extra)],
                              now_s=extra.get('t',1),max_gap_s=1)

    def test_synchronized_idle_and_motion(self):
        bms=[sample(0,-1,2),sample(2,-3,2)]
        phases=measured_duty([0.,1.,2.],dict(moving=[True,False],idle=[False,True]),
                             bms,max_gap_s=2)
        self.assertAlmostEqual(phases['phase_wh']['moving'],15/3600)
        self.assertAlmostEqual(phases['phase_wh']['idle'],25/3600)
        self.assertAlmostEqual(phases['terminal_output_wh'],40/3600)
        with self.assertRaises(ValueError):
            measured_duty([0.,3.],dict(moving=[True]),bms,max_gap_s=2)

    def test_incomplete_and_archived_runs(self):
        with TemporaryDirectory() as tmp:
            path=Path(tmp)
            self.assertEqual(audit(path)['status'],'HOLD_UNVERIFIED')
            for file in ('run.json','mobile.json'):
                (path/file).write_text('{}')
            report=audit(path)
            self.assertEqual(report['status'],'HOLD_UNVERIFIED')
            self.assertFalse(report['dispatch_allowed'])
            self.assertFalse(report['devices'])
            self.assertIn('Safety ratings not applied',report['gaps'][0])

    @unittest.skipUnless(os.getenv('GMR_ENERGY_RUN'),'Optional read-only Safety receipt')
    def test_real_safety_receipt(self):
        r=audit(Path(os.environ['GMR_ENERGY_RUN']),missions=2)
        self.assertEqual(r['status'],'HOLD_UNVERIFIED')
        self.assertEqual(r['trace']['physics_intervals'],304740)
        self.assertEqual(r['trace']['captures'],64)
        self.assertEqual(r['estimated_scan_plus_drive_s'],4769.7)
        self.assertEqual(r['trace']['duration_s'],1523.7)
        self.assertIsNone(r['devices']['rover']['measured_wh'])
        self.assertFalse(r['dispatch_allowed'])
        self.assertEqual(len(r['missions']),1)

    @unittest.skipUnless(os.getenv('GMR_ENERGY_RUN'),'Optional Safety receipt corruption test')
    def test_invalid_trace_digest(self):
        source=Path(os.environ['GMR_ENERGY_RUN'])
        with TemporaryDirectory() as tmp:
            out=Path(tmp)
            for name in ('summary.json','run.json','mobile.json'):
                (out/name).write_bytes((source/name).read_bytes())
            (out/'mobile-physics-motion.bin').write_bytes(b'corrupt scratch trace')
            r=audit(out)
            self.assertEqual(r['status'],'HOLD_FAILED')
            self.assertIn('Invalid time trace',r['gaps'][0])
            self.assertFalse(r['actuation_authorized'])

    @unittest.skipUnless(os.getenv('GMR_ENERGY_RUN'),'Optional Safety metadata stop test')
    def test_terminal_contact_preserves_hold_report(self):
        source=Path(os.environ['GMR_ENERGY_RUN'])
        with TemporaryDirectory() as tmp:
            out=Path(tmp)
            (out/'run.json').write_bytes((source/'run.json').read_bytes())
            meta=json.loads((source/'mobile.json').read_bytes())
            # Two-row fixture in a separate scratch directory. No production data modified.
            payload=bytes(73)+struct.pack('<9dB',.005,*([0.]*8),3)
            meta['collisions']=[{'kind':'test only'}]
            meta['sweep']['intervals']=1
            meta['sweep']['trace'].update(rows=2,sha256=hashlib.sha256(payload).hexdigest())
            (out/'mobile-physics-motion.bin').write_bytes(payload)
            (out/'mobile.json').write_text(json.dumps(meta))
            r=audit(out)
            self.assertEqual((r['status'],r['mode']),('HOLD_FAILED','post_run'))
            self.assertFalse(r['dispatch_allowed'])


if __name__ == '__main__':
    unittest.main()
