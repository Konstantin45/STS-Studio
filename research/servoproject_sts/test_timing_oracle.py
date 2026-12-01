"""Actual ARM callback/interpolator + original host timing regressions."""
import os
from pathlib import Path
import unittest

from diagnostics.servoproject_oracle.calibration import load
from types import SimpleNamespace
from .timing_oracle import TimingFixture, audit_fit_intervals, audit_source_clock


BUILD = Path(os.environ.get('SOURCE_CORE_BUILD','build/reference-budget/cpp-core-fixture'))


@unittest.skipUnless((BUILD/'NONFLASHABLE-cpp-core.elf').exists(),
                     'Build the explicit nonflashable C++ core fixture first.')
class TimingOracleTests(unittest.TestCase):
    def test_source_delay_array_means_two_submitted_cycles_not_three(self):
        f=TimingFixture(BUILD)
        commands=list(range(60,160))
        rows=f.experiment(commands)
        # Read callback queues command[j] only AFTER this run. Thus run i
        # submits command[i-1]; the original length-three buffer returns i-3.
        self.assertEqual([r['source_pwm'] for r in rows[3:]],commands[:-3])
        self.assertNotEqual(rows[30]['loaded_sequence'], rows[30]['sequence'])

    def test_second_packet_delivery_does_not_add_a_control_cycle_delay(self):
        # Same source event timestamps and command periods, only response
        # delivery differs. Neither AF read nor USB delay triggers another
        # onComCycle/onReceiveComplete or shifts the source's host delay array.
        commands=[(-1 if i//15%2 else 1)*60 for i in range(180)]
        cases=[]
        for delivery in (1200,3200):
            f=TimingFixture(BUILD,delivery_us=delivery)
            # Equal initialized source state/history; this comparison isolates
            # delivery only, rather than changing initialization event cadence.
            f.delivery_delay=2400
            f.initialize()
            f.delivery_delay=delivery
            f.initialize=lambda:None
            cases.append((f,f.experiment(commands)))
        for row_a,row_b in zip(cases[0][1],cases[1][1]):
            for field in ('source_pwm','source_time','source_position','snapshot_pwm','sensor_us'):
                self.assertEqual(row_a[field],row_b[field],field)

    def test_real_loop_counter_clock_and_one_lost_reply(self):
        f=TimingFixture(BUILD)
        f.initialize()
        self.assertAlmostEqual(f.servo.remoteTimeHandler.loopCycleTime,.0006)
        f.servo.getTime()
        f.servo.setOpenLoopControlSignal(75,True)
        f.lose_one_reply=True
        cycles,reads=len(f.cycles),f.receive_attempts
        f.run()
        self.assertEqual(len(f.cycles)-cycles,1)
        self.assertEqual(f.receive_attempts-reads,2)
        before=(f.servo.getTime(),f.bus.last_receipt.loop_tick)
        f.servo.setOpenLoopControlSignal(80,True)
        f.run()
        self.assertAlmostEqual(f.servo.getTime()-before[0],
            (f.bus.last_receipt.loop_tick-before[1])/6_000_000)

    def test_wall_clock_jump_cannot_be_mistaken_for_device_acquisition_time(self):
        f=TimingFixture(BUILD)
        f.initialize()
        f.initialize=lambda:None
        # Source uses local elapsed time to choose the wrap count of an 8-bit
        # loop counter. A large local-clock jump can pick the wrong multiple
        # of 256 even though actual device ticks remain continuous.
        jump_at=f.now+40_000
        f.source.time=SimpleNamespace(time=lambda:f.now/1_000_000+(0.2 if f.now>=jump_at else 0))
        rows=f.experiment([60]*40)
        result=audit_source_clock(rows)
        self.assertFalse(result['source_clock_matches_loop'])
        self.assertAlmostEqual(result['max_increment_error_s'],256*.0006)

    def test_original_const_pwm_selector_is_not_exact_physical_edge_mask(self):
        commands=[(-1 if i//15%2 else 1)*(60+i//60) for i in range(600)]
        for label,options in [('source',dict(snapshot_us=20,receive_us=250,delivery_us=800)),
                              ('sts',dict(snapshot_us=900,receive_us=900,delivery_us=2400))]:
            with self.subTest(label=label):
                f=TimingFixture(BUILD,**options)
                rows=f.experiment(commands)
                result=audit_fit_intervals(rows,f.trace)
                self.assertGreater(result['valid_count'],150)
                self.assertTrue(result['contaminated'])
                # Both original and STS schedules can retain one fractional
                # PWM transition at the end of a selected velocity interval.
                self.assertEqual(max(d['nonconstant_duration_us'] for d in result['contaminated']),600)
                for before,after in zip(rows[1:],rows[2:]):
                    self.assertAlmostEqual(after['source_time']-before['source_time'],
                        (after['sensor_us']-before['sensor_us'])/1_000_000)


class DelayEstimatorTests(unittest.TestCase):
    def test_find_pwm_change_delay_is_run_length_not_actuation_latency(self):
        method=load().findPwmChangeDelay
        pwm=[(-1 if i//15%2 else 1)*60 for i in range(3000)]
        # Moving the physical response by any lag cannot enter this function:
        # it receives only the PWM values. A whole-cycle shift of a periodic
        # PWM train leaves the same lower-quantile run length as well.
        self.assertEqual(method(pwm),14)
        self.assertEqual(method([0]*9+pwm),14)


if __name__=='__main__':
    unittest.main()
