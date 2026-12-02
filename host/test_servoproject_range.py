from dataclasses import replace
import math
from types import SimpleNamespace
import unittest

import servoproject_range as ranges
from research.servoproject_sts.test_capture import Servo,receipt


class RangeTests(unittest.TestCase):
    def runtime(self,output_limit=12288,tick_step=60000):
        s=Servo();s.scale=2*math.pi/4096;s.offset=0;base=receipt(s,.01)
        state=dict(i=100,motor=1000,output=4090,command=0,applied=0)
        def row():return replace(base,sequence=state['i'],cycle_tick=state['i']*tick_step,
            motor_tick=state['i']*tick_step,output_tick=state['i']*tick_step,motor_count=state['i']*20,
            output_count=state['i']*10,motor_unwrapped=state['motor'],output_raw=state['output']%4096,
            physical_pwm=state['applied'])
        s.getPosition=lambda output=False:(state['output'] if output else state['motor']/1380)*s.scale
        commands=[]
        def command(value,pwm):state['command']=value;commands.append(value)
        s.setOpenLoopControlSignal=command
        def cycle():
            state['i']+=1
            if state['applied']:
                direction=1 if state['applied']>0 else -1
                state['motor']+=2760*direction;state['output']+=2*direction
            r=row();state['applied']=state['command'];return r
        rt=SimpleNamespace(source=SimpleNamespace(servo=s),native=bytes(49),period=.01,cycle=cycle,
            config=dict(arm=dict(motor_limits=[-20000000,20000000],output_limits=[-8192,output_limit],max_lease_ticks=1500000)))
        return rt,state,row(),commands

    def test_high_probe_records_actual_tail_speeds_wrap_and_zero_stop(self):
        for sign in (1,-1):
            rt,state,start,commands=self.runtime();trial={'receipts':[]}
            rows=ranges.probe(rt,sign,300,.2,[start],trial,{'output_scaling':1/16})
            self.assertGreaterEqual(len(rows),10)
            motion=trial['motion'];self.assertAlmostEqual(motion['tail_motor_speed_deg_s'],sign*360/4096*2/.01)
            self.assertAlmostEqual(motion['motor_output_difference_deg'],0)
            self.assertAlmostEqual(motion['mean_motor_acquisition_hz'],2000)
            self.assertFalse(motion['unwrap_gap_qualified']);self.assertIsNone(motion['maximum_internal_motor_gap_s'])
            self.assertEqual(trial['stop_receipts'][-1].physical_pwm,0);self.assertEqual(state['applied'],0)
            self.assertEqual(commands[-1],0);self.assertEqual(trial['stop_reason'],'requested_duration')

    def test_insufficient_travel_headroom_never_commands_nonzero_pwm(self):
        rt,state,start,commands=self.runtime(output_limit=4091);trial={'receipts':[]}
        with self.assertRaisesRegex(ValueError,'no recenter'):
            ranges.probe(rt,1,300,.2,[start],trial,{'output_scaling':1/16})
        self.assertEqual(commands,[0]);self.assertEqual(state['applied'],0)
        self.assertEqual(trial['stop_reason'],'arm_headroom')

    def test_delivery_jitter_extends_to_ten_receipts_within_travel_budget(self):
        rt,state,start,commands=self.runtime(tick_step=150000);trial={'receipts':[]}
        rows=ranges.probe(rt,1,300,.1,[start],trial,{'output_scaling':1/16})
        self.assertEqual(len(rows),10);self.assertTrue(trial['speed_evidence_complete'])
        self.assertGreater(trial['motion']['device_seconds'],.1)
        self.assertEqual(commands[-1],0)

    def test_reversed_motor_and_negative_scaling_keep_signed_speed_evidence(self):
        rt,state,start,_=self.runtime();trial={'receipts':[]}
        rows=ranges.probe(rt,1,300,.2,[start],trial,{'output_scaling':1/16})
        self.assertLess(ranges.summary(rows,-1/16,2*math.pi/4096)['tail_motor_speed_deg_s'],0)
        self.assertGreater(ranges.summary(rows,-1/16,2*math.pi/4096,True)['tail_motor_speed_deg_s'],0)


if __name__=='__main__':unittest.main()
