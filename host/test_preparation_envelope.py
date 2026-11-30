"""Preparation uses both sides of a complete measured travel envelope."""
import copy
import json
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import drive_range as dr


def recorded():
    data=json.loads((Path(__file__).resolve().parents[1]/'calibration/tests/fixtures/preparation-room-2f3a.json').read_text())
    epoch=data['direct_encoder_epoch']
    return SimpleNamespace(id=data['id'],uid=data['uid'],lo=2016,hi=2080,cap=120,output_zero=85,
        measurement_setup=dict(label='range',direct_pwm_only=True,generation=epoch['generation'],base_crc32=epoch['crc32']),
        metrics=dict(encoder_health=data['encoder_health'],direct_encoder_epoch=epoch,
                     drive_range=dict(threshold_window=dict(origin_policy='released_pose_v1'),probes=data['probes'])))


def rest(pos,phase,tick):
    raw=(pos+85)%4096
    row=dict(native=pos,output_raw=raw,rotor=phase,motor_raw=phase%16384,tick=tick,
        motor_tick=tick-100,output_tick=tick-200,motor_sample_count=tick//3000,output_sample_count=tick//6000,
        pwm_seq=1,pwm_tick=100,applied_pwm=0,motor_errors=2,output_errors=1)
    bracket=dict(verified=True,released_tick=tick,register_native=pos,canonical=[pos]*3,raw=[raw]*2,
        before_tick=tick+6000,after_tick=tick+12000)
    row['native_bracket']=bracket
    return [row],dict(native=pos,motor_phase=phase%16384,released_output_counts=[pos,pos],native_bracket=bracket),0


class PreparationEnvelopeTests(unittest.TestCase):
    def test_2f3a_complete_encoder_coast_proves_inward_nine_and_reverse_four(self):
        run=recorded()
        selected=dr.encoder_preparation(run,-1,50)
        self.assertEqual((selected['level'],selected['width_ms'],selected['observed_pulses']),(60,33,5))
        envelope=selected['directional_excursion_counts']
        self.assertEqual((math.ceil(2+2*envelope['negative']),math.ceil(2+2*envelope['positive'])),(9,4))
        self.assertEqual(envelope['positive'],1)
        # An absent coast bound cannot be replaced with a zero reverse excursion.
        run.metrics['encoder_health']['pulses'][0]['released_stop'].pop('peak_coast_motor')
        self.assertNotIn('directional_excursion_counts',dr.encoder_preparation(run,-1,50))

    def test_complete_envelope_is_symmetric_under_sign_and_catches_recoil_past_origin(self):
        pulse=recorded().metrics['encoder_health']['pulses'][-1]
        original=dr.encoder_excursion_bounds(pulse)
        mirror=copy.deepcopy(pulse)
        zero=mirror['start_frame']['zero']
        mirror['motor_ticks']=2*zero['rotor']-mirror['motor_ticks']
        mirror['lease_native']=2*zero['native']-mirror['lease_native']
        for axis in ('motor','output'):
            powered=mirror['powered_'+axis]
            powered['min_counts'],powered['max_counts']=-powered['max_counts'],-powered['min_counts']
        self.assertEqual(dr.encoder_excursion_bounds(mirror),dict(negative=original['positive'],positive=original['negative']))
        pulse['released_stop']['peak_coast_output']=10
        self.assertGreaterEqual(dr.encoder_excursion_bounds(pulse)['positive'],8)

    def test_phase_preparation_at_2069_chooses_measured_inward_pulse_and_keeps_phase_gate(self):
        run=recorded()
        initial=rest(2069,7552,900000)
        previous=next(p for p in reversed(run.metrics['drive_range']['probes'])
                      if (p['level'],p['physical_sign'],p['repeat'])==(55,-1,3))
        self.assertLess(dr.phase_separation(initial[1]['motor_phase'],previous['start_motor_raw']),1024)
        def pulse(active,level,sign,width,label,*,before):
            self.assertEqual((level,sign,width),(55,-1,50))
            self.assertEqual((active.lo,active.hi),(2016,2080))
            raise RuntimeError('independent phase still needs measurement')
        with patch.object(dr,'released_pulse',side_effect=pulse),self.assertRaisesRegex(RuntimeError,'still needs'):
            dr.prepare_launch(run,(2025,2071),'phase',initial=initial,previous=previous,
                              phase_level=55,required_bounds=(2024,2072))

    def test_recoils_can_select_recorded_encoder_waveform_with_asymmetric_arm_reserve(self):
        for arm_offset,success in ((0,True),(4,False)):
            run=recorded()
            current=rest(2073,12856,900000)
            requests=[]
            def pulse(active,level,sign,width,label,*,before):
                nonlocal current
                row=current[0][-1];tick=row['tick']+60000
                origin=2073+(arm_offset if level==60 else 0)
                guard=SimpleNamespace(origin=origin,raw_origin=row['output_raw'],arm_status_tick=tick-15000,
                    errors=dict(motor_errors=2,output_errors=1))
                zero=dict(row,native=origin,tick=tick,motor_tick=tick-100,output_tick=tick-200,
                    motor_sample_count=tick//3000,output_sample_count=tick//6000)
                if level==60 and arm_offset:
                    # Isolate the second hardware-clearance check; consistency
                    # validation is independently exercised by the frame tests.
                    with patch.object(dr,'checked_direct_start',return_value=[origin]*4):
                        before(guard,zero)
                else:
                    before(guard,zero)
                requests.append((level,sign,width))
                if level==60:
                    self.assertEqual(run.metrics['pwm_preparation'][-1]['required_directional_room_counts'],[9,4])
                    raise RuntimeError('ready for measured inward waveform')
                self.assertEqual((level,sign,width),(50,-1,50))
                samples=[dict(zero,motor_tick=tick+12000*i,rotor=zero['rotor']-200*i,applied_pwm=-level)
                         for i in range(4)]
                current=rest(2073,row['rotor']-16,tick+1200000)
                return guard,zero,samples,bytes(32)
            expected=RuntimeError if success else dr.RangeRejected
            with patch.object(dr,'released_pulse',side_effect=pulse),patch.object(dr,'measured_rest',side_effect=lambda *_:current), \
                    self.assertRaises(expected):
                dr.prepare_launch(run,(2025,2071),'recoils',initial=current,required_bounds=(2024,2072))
            self.assertEqual(requests,[(50,-1,50)]*2+([(60,-1,33)] if success else []))
            self.assertEqual((run.lo,run.hi),(2016,2080))


if __name__=='__main__':
    unittest.main()
