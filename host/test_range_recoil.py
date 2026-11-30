import unittest
from types import SimpleNamespace
from unittest.mock import patch

import drive_range as dr


def bench():
    errors=dict(motor_errors=3,output_errors=0)
    uid="564a574c30343107484b3735"
    run_id="d880a34d34f84f5d91fd98dcfc23c9f1"
    epoch=dict(uid=uid,run_id=run_id,generation=13,crc32=3954601569,errors=errors,recovery_tx=None)
    # Encoder pulse peak and settled displacements recorded in d880, including
    # examples of these same settings that sprang back in a different phase.
    measured=[(50,40,.3282608695652174,154,0),(60,33,.8260869565217391,100,0),
              (60,33,.8710144927536232,-5,0),(50,40,2.0007246376811594,-2702,-2),
              (60,33,2.127536231884058,-2733,-2),(60,33,2.294202898550725,-2887,-2)]
    pulses=[]
    for i,(level,width,peak,mt,output) in enumerate(measured):
        pulses.append(dict(direction=-1,requested_physical_pwm=-level,width_ms=width,actual_pwm_ms=width-1,
            peak_excursion_counts=peak,released_pulse_motor_ticks=mt,released_pulse_output_counts=output,
            applied_pwm=-level,segment=f"encoder-{i}",powered_motor=dict(samples=9,min_counts=-1231),
            powered_output=dict(samples=9,min_counts=-1),
            released_stop=dict(token=123,sequence=1,stop_tick=1000+i,distinct_samples=30,window_ms=198,
                               output_span=0,motor_span=1,motor_rest_limit=1)))
    probes=[dict(level=45,physical_sign=-1,working=True,displacement_motor_counts=1200,
                 signed_output_travel_counts=2,start_excursion_counts=2)]
    return SimpleNamespace(id=run_id,uid=uid,lo=4031,hi=4095,cap=120,output_zero=85,
        measurement_setup=dict(label="range",direct_pwm_only=True,generation=13,base_crc32=epoch["crc32"]),
        metrics=dict(direct_encoder_epoch=epoch,pwm_start_errors=[3,0],
            encoder_health=dict(method="timed_direct_pwm",state="ok",baseline_errors=errors,
                                excursion_limit_counts=8,pulses=pulses),
            drive_range=dict(threshold_window=dict(origin_policy="released_native_v2"),probes=probes)))


class RangeRecoilTests(unittest.TestCase):
    def test_only_a_measured_complete_pulse_in_this_profile_and_run_is_available(self):
        run=bench()
        candidate=dr.encoder_preparation(run,-1,45)
        self.assertEqual((candidate["level"],candidate["width_ms"],candidate["observed_pulses"]),(50,40,2))
        self.assertEqual(candidate["peak_excursion_counts"],2.0007246376811594)
        self.assertIsNone(dr.encoder_preparation(run,1,45))
        # A larger excursion in an unsuccessful trial still sets the reserve.
        pulses=run.metrics["encoder_health"]["pulses"]
        pulses[0]["peak_excursion_counts"]=3.81
        self.assertEqual(dr.encoder_preparation(run,-1,45)["peak_excursion_counts"],3.81)
        pulses[0]["released_stop"]={}
        self.assertEqual(dr.encoder_preparation(run,-1,45)["level"],60)
        for k,v in (("run_id","another"),("uid","another"),("generation",12),("crc32",0),("recovery_tx",7)):
            other=bench()
            other.metrics["direct_encoder_epoch"][k]=v
            self.assertIsNone(dr.encoder_preparation(other,-1,45))

    def prepare(self,*,outward_offset=0,retained=2702,advance=2):
        run=self.run_data=bench()
        self.commands=[]
        pos,rotor=4088,515612
        tick,seq,edge=900000,1,200000
        def rest():
            nonlocal tick
            tick+=1_200_000
            raw=(pos+85)%4096
            row=dict(tick=tick,motor_tick=tick-2,output_tick=tick-5,rotor=rotor,motor_raw=rotor%16384,
                     output_raw=raw,native=pos,pwm_seq=seq,pwm_tick=edge,applied_pwm=0,
                     motor_sample_count=tick//3000,output_sample_count=tick//6000,motor_errors=3,output_errors=0)
            bracket=dict(verified=True,released_tick=tick,register_native=pos,raw=[raw,raw],canonical=[pos]*3,
                         before_tick=tick+3000,after_tick=tick+9000)
            row["native_bracket"]=bracket
            return [row],dict(native=pos,motor_phase=rotor%16384,released_output_counts=[pos,pos],native_bracket=bracket),1
        current=rest()
        def pulse(run,level,sign,width,label,*,before):
            nonlocal current,pos,rotor,tick,seq,edge
            answer=[(45,50,581,192,0),(45,50,359,16,0),(50,40,1231,retained,advance)][len(self.commands)]
            self.assertEqual((level,sign,width),(answer[0],-1,answer[1]))
            raw=current[0][-1]["output_raw"]
            origin=pos+(outward_offset if level==50 else 0)
            guard=SimpleNamespace(origin=origin,raw_origin=raw,arm_status_tick=tick+12000,errors=dict(motor_errors=3,output_errors=0))
            tick+=60000
            zero=dict(current[0][-1],native=origin,tick=tick,motor_tick=tick-2,output_tick=tick-5,
                      motor_sample_count=tick//3000,output_sample_count=tick//6000)
            before(guard,zero)
            self.commands.append((level,width))
            samples=[dict(zero,motor_tick=tick+12000*i,rotor=rotor-answer[2]*i//3,applied_pwm=-level)
                     for i in range(4)]
            rotor-=answer[3];pos-=answer[4]
            tick+=width*6000;seq+=2;edge=tick
            current=rest()
            return guard,zero,samples,tick.to_bytes(4,"little").rjust(28,b"\0")
        with patch.object(dr,"released_pulse",side_effect=pulse),patch.object(dr,"measured_rest",side_effect=lambda *_:current):
            return dr.prepare_launch(run,(4040,4086),"pwm-prepare-threshold-replay",initial=current)

    def test_d880_recoil_uses_one_encoder_preparation_without_qualifying_a_level(self):
        # Only the two weak preparations and the encoder source precede d880's
        # stop. This successful response to the extra command is simulated.
        self.assertEqual(self.prepare()[2],4086)
        self.assertEqual(self.commands,[(45,50),(45,50),(50,40)])
        report=self.run_data.metrics["pwm_preparation"][-1]
        self.assertEqual((report["purpose"],report["required_preparation_room_counts"]),("encoder_measured_preparation",7))
        self.assertEqual(report["encoder_pulse"]["released_motor_ticks"],-2702)
        self.assertEqual(len(self.run_data.metrics["drive_range"]["probes"]),1)
        with self.assertRaisesRegex(dr.RangeRejected,"only 6 counts"):
            self.prepare(outward_offset=1)
        self.assertEqual(len(self.commands),2)
        with self.assertRaisesRegex(dr.RangeRejected,"Retained 15 signed motor ticks and 0 output"):
            self.prepare(retained=15,advance=0)
        self.assertEqual(len(self.commands),3)
        # The deadline belongs to the original preparation and is checked again
        # at ARM. Selecting a different waveform cannot start another 12 seconds.
        with patch.object(dr.time,"monotonic",side_effect=[0,0,0,4,4,11,12]),self.assertRaisesRegex(dr.RangeRejected,"deadline"):
            self.prepare()
        self.assertEqual(self.commands,[(45,50),(45,50)])
