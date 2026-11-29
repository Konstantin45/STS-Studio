import threading
import unittest
from types import SimpleNamespace

from calibration_workflow import Run, status


class LivePlotTests(unittest.TestCase):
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
        for i in range(500):
            run.plot_sample("back",(6000*i,6000*i,i,6000*i,0),1500,"",0)
        plot=status(session)["live_plot"]
        self.assertEqual(len(plot["points"]),480)
        self.assertEqual(plot["points"][-1],(499,1500,None,499/1380,0,499,499))
        self.assertEqual(plot["label"],"back")
        run.view["state"]="completed"
        self.assertNotIn("live_plot",status(session))
