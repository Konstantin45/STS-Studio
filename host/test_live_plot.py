import threading
import unittest
from dataclasses import fields, replace
from types import SimpleNamespace

from calibration_workflow import Run, status
import servoproject_calibration as source
from research.servoproject_sts.adapter import Receipt


class LivePlotTests(unittest.TestCase):
    def test_source_chart_observes_only_fresh_attempt_receipts_or_released_pause_rows(self):
        receipt=Receipt(**dict.fromkeys((f.name for f in fields(Receipt)),0))
        run=SimpleNamespace(runtime=SimpleNamespace(source=object(),previous=receipt,angle_epoch=4),
            id='run',view={},session=SimpleNamespace(lock=threading.RLock()),steps={'range':{}})
        source.Run.begin_stage(run,'range')
        self.assertIsNone(source.live_shafts(run)['point'])
        run.runtime.previous=replace(receipt,cycle_tick=120,motor_tick=110,motor_unwrapped=-123,
                                     output_tick=115,output_raw=2047)
        self.assertEqual(source.live_shafts(run),dict(epoch=[1,4],point=[120,110,-123,115,2047],output_frame='sensor'))
        source.Run.begin_stage(run,'range')
        self.assertEqual(source.live_shafts(run)['epoch'],[2,4])
        self.assertIsNone(source.live_shafts(run)['point'])
        run.runtime.source=None
        rows=[dict(tick=200,motor_tick=197,motor_unwrapped=13,output_tick=199,output_raw=999)]
        run.angle_pause=rows,len(rows)
        self.assertIsNone(source.live_shafts(run)['point'])
        rows.append(dict(tick=300,motor_tick=297,motor_unwrapped=12,output_tick=299,output_raw=777))
        self.assertEqual(source.live_shafts(run)['point'],[300,297,12,299,777])

    def test_device_time_wrap_and_segment_origin(self):
        session=SimpleNamespace(lock=threading.RLock())
        run=Run(session,{},1,"demo","returns","bare",32)
        session.calibration_run=run
        run.center=1500
        run.plot_sample("out",(2**32-3000,2**32-3600,2**31-1,2**32-4200,0),1502,1505,20)
        run.plot_sample("out",(3000,2400,-2**31+1379,1800,0),1503,1505,-4)
        plot=status(session)["live_plot"]
        self.assertEqual(plot["origin_count"],1500)
        self.assertEqual(plot["points"],[(0,1502,1505,0,20,-.1,-.2),(1,1503,1505,1,-4,.9,.8)])
        self.assertEqual(status(session)['live_shafts']['point'],[3000,2400,2**31+1379,1800,1503])
        for i in range(500):
            run.plot_sample("back",(6000*i,6000*i,i,6000*i,0),1500,"",0)
        plot=status(session)["live_plot"]
        self.assertEqual(len(plot["points"]),480)
        self.assertEqual(plot["points"][-1],(499,1500,None,499/1380,0,499,499))
        self.assertEqual(plot["label"],"back")
        run.view["state"]="completed"
        self.assertNotIn("live_plot",status(session))
