import copy
import json
from pathlib import Path
import struct
import unittest
from unittest.mock import patch

import device
import holding_control as control
import holding_evidence as hold
from test_holding_evidence import effort_samples

SETTINGS = bytes([1, 6, 24, 3, 12])


def frame(integral=0, target=0, velocity=0):
    return b'DF\1\0'+SETTINGS+bytes([0, 16, 1])+struct.pack('<5i', velocity, target, 0, 0, integral)


def records(fn, *, target=lambda t:0, velocity=lambda t:0, origin=0):
    result=[]
    for i in range(32):
        t=i/4+.1
        before=(origin+round(t*6e6))&device.MASK
        after=(before+6000)&device.MASK
        ns=round(t*1e9)
        result.append(dict(before=dict(tick=before,motor_tick=before,output_tick=before,
                                       host_read_start_ns=ns,host_read_end_ns=ns+100),
                           after=dict(tick=after,motor_tick=after,output_tick=after,
                                      host_read_start_ns=ns+300,host_read_end_ns=ns+400),
                           host_read_start_ns=ns+100,host_read_end_ns=ns+300,
                           acquisition_atomic=False,raw_hex=frame(fn(t),target(t),velocity(t)).hex()))
    return result


def assess(rs,origin=0):
    return control.assess(rs,origin,(origin+8*6_000_000)&device.MASK,SETTINGS,120)


class HoldingControlTests(unittest.TestCase):
    def test_actual_false_clears_have_resolved_charge_and_constant_load_remains_clear(self):
        fixture=json.loads((Path(__file__).parent/'testdata/holding_integral_real.json').read_text())
        for case in fixture['cases']:
            with self.subTest(name=case['name']):
                rows=[dict(zip(fixture['columns'],r))for r in case['rows']]
                old=hold.qualify(rows,24,120,method=hold.EFFORT_ONLY_METHOD)
                self.assertEqual(old['state'],'clear')
                observations=[dict(zip(fixture['observation_columns'],r))for r in case['observations']]
                current=control.window_summary(observations,rows[-1]['tick'])
                self.assertEqual(current['state'],case['expected_control'],current)
                # Old decoded diagnostics cannot become fabricated DF32/host proof.
                self.assertFalse(control.verified(dict(control_trend=current)))

    def test_df32_signed_layout_and_units(self):
        decoded=control.decode(frame(-12345,7,-11),SETTINGS)
        self.assertEqual(decoded,dict(velocity_q4=-11,target_q4=7,integral_q8=-12345,
                                      candidate_pwm=0,native_pwm=0))
        for raw in (frame()[:-1],b'OB\1'+frame()[3:],frame()[:4]+bytes(5)+frame()[9:],
                    frame()[:9]+b'\1'+frame()[10:],frame()[:11]+b'\0'+frame()[12:]):
            with self.subTest(raw=raw),self.assertRaises(ValueError):control.decode(raw,SETTINGS)

    def test_resolved_signed_charge_with_sub_pwm_quantization_and_clock_wrap(self):
        for sign in (-1,1):
            for origin in (0,0xffff0000):
                result=assess(records(lambda t:sign*round(t*16),target=lambda t:sign,origin=origin),origin)
                self.assertEqual(result['state'],'settling')
                self.assertEqual(result['direction'],sign)
                self.assertEqual(result['quantum_q8'],1)
                self.assertEqual(result['windows'][-1]['end_tick'],(origin+48_000_000)&device.MASK)

    def test_nonzero_static_load_conditional_freeze_and_reversible_noise_allowed(self):
        for fn,target,velocity in ((lambda t:75*256,lambda t:0,lambda t:0),
                                    (lambda t:-75*256,lambda t:4,lambda t:0),
                                    (lambda t:100+(int(t*4)%2)*5,lambda t:1 if int(t*4)%2 else -1,lambda t:0)):
            result=assess(records(fn,target=target,velocity=velocity))
            self.assertEqual(result['state'],'clear',result)
        # A changing I alone cannot certify persistent velocity-error agreement.
        result=assess(records(lambda t:round(t*20),target=lambda t:1 if int(t*4)%2 else -1))
        self.assertEqual(result['state'],'clear')
        self.assertFalse(result['error_consistent'])

    def test_complete_read_brackets_not_host_arrival_or_invented_midpoints(self):
        base=records(lambda t:0)
        self.assertEqual(assess(base)['state'],'clear')
        for modify in (lambda r:r['after'].update(tick=r['before']['tick']-1),
                       lambda r:r.update(host_read_start_ns=r['after']['host_read_end_ns']+1),
                       lambda r:r.update(acquisition_atomic=True),
                       lambda r:r.pop('after')):
            bad=copy.deepcopy(base);modify(bad[-1])
            self.assertEqual(assess(bad)['state'],'incomplete')
        # Remove enough records from the final second. No host-time extrapolation.
        sparse=base[:-3]
        self.assertEqual(assess(sparse)['state'],'incomplete')
        # One read crossing a second boundary cannot count in both windows.
        bad=copy.deepcopy(base)
        for r in bad[-4:]:r['after']['tick']=48_000_001
        self.assertEqual(assess(bad)['state'],'incomplete')

    def test_read_failure_retained_and_sufficient_remaining_tail_can_still_qualify(self):
        rs=records(lambda t:0)
        rs[-1].pop('raw_hex');rs[-1]['error']='TimeoutError: no DF reply'
        result=assess(rs)
        self.assertEqual(result['state'],'clear')
        self.assertEqual(result['observations'][-1]['error'],rs[-1]['error'])
        for r in rs[-3:]:r.pop('raw_hex',None);r['error']='TimeoutError: no DF reply'
        self.assertEqual(assess(rs)['state'],'incomplete')

    def test_sampler_preserves_error_and_requires_next_snapshot(self):
        rs=[];sampler=control.Sampler(rs,SETTINGS)
        row=dict(tick=0,motor_tick=0,output_tick=0,host_read_start_ns=0,host_read_end_ns=1)
        class Guard:
            def read(self,*args):raise TimeoutError('DF only')
        with patch.object(control.time,'perf_counter_ns',side_effect=[2,3]):sampler.read(Guard(),row)
        self.assertIn('error',rs[0]);self.assertNotIn('after',rs[0])
        sampler.after(dict(row,tick=6000,motor_tick=6000,output_tick=6000,host_read_start_ns=4,host_read_end_ns=5))
        self.assertEqual(rs[0]['after']['tick'],6000)

    def test_only_correlated_i2c_status_defers_to_normal_ds_counter_classification(self):
        row=dict(tick=0,motor_tick=0,output_tick=0,host_read_start_ns=0,host_read_end_ns=1)
        for status in (1,2,4):
            rs=[];sampler=control.Sampler(rs,SETTINGS)
            packet=b'\xff\xff'+bytes([1,34,status])+frame()+b'\0'
            class Guard:
                node=1
                def read(self,*args):raise device.STSReadError(1,0xA0,32,packet)
            if status==2:sampler.read(Guard(),row)
            else:
                with self.assertRaises(device.STSReadError):sampler.read(Guard(),row)
            self.assertEqual(rs[0]['error_frame_hex'],packet.hex())
            self.assertNotIn('raw_hex',rs[0])

    def test_v4_receipt_recomputes_raw_control_and_cannot_upgrade_v3(self):
        rows=effort_samples(lambda t:40)
        self.assertEqual(hold.qualify(rows,2,120)['state'],'incomplete')
        # This fixture's DS tick has a1700-tick offset; use its actual bounds.
        start=rows[0]['tick'];rs=records(lambda t:40*256,origin=start)
        evidence=hold.qualify(rows,2,120,method=hold.METHOD,controls=rs,settings=SETTINGS)
        evidence.update(owner_verified=True,released='owned',rest_windows=[dict(verified=True)])
        self.assertEqual(evidence['state'],'clear');self.assertTrue(hold.verified_receipt(evidence))
        tampered=copy.deepcopy(evidence);tampered['control_trend']['windows'][0]['median_q8']+=1
        self.assertFalse(hold.verified_receipt(tampered))
        legacy=hold.qualify(rows,2,120,method=hold.EFFORT_ONLY_METHOD)
        legacy.update(owner_verified=True,released='owned',rest_windows=[dict(verified=True)])
        self.assertTrue(hold.verified_receipt(legacy))
        self.assertFalse(hold.verified_receipt(dict(legacy,method=hold.METHOD)))


if __name__=='__main__':unittest.main()
