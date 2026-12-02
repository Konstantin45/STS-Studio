import unittest
from types import SimpleNamespace
from unittest.mock import patch
import controls
import studio


class NativeEnableAck(unittest.TestCase):
    def test_disconnect_and_sample_age_clear_live_state(self):
        with patch.object(studio.Session,'poll'),patch.object(studio.report_selection,'restore'),patch.object(studio,'calibration',return_value=None):
            session=studio.Session()
            try:
                session.serial=SimpleNamespace(close=lambda:None);session.source='live';session.selected=1
                session.details={'position_counts':2048}
                with patch.object(studio.time,'monotonic',return_value=100):
                    session.output_sample=(session.trace.capture_id,1,99)
                    self.assertTrue(session.state({})['telemetry_fresh'])
                    session.output_sample=(session.trace.capture_id,1,97)
                    self.assertFalse(session.state({})['telemetry_fresh'])
                session.disconnect()
                self.assertEqual(session.details,{})
                self.assertIsNone(session.output_sample)
                self.assertFalse(session.state({})['telemetry_fresh'])
            finally:session.close()

    def test_source_release_finishes_ack_before_verification(self):
        events=[]
        session=SimpleNamespace(serial=object(),selected=1,scanning=[],devices={1:{'source_firmware':{'version':'0.5.18'}}})
        def read(port,node,address,length,**kw):
            events.append(('read',address))
            return {3:bytes((9,3,1)),8:b'\1',40:b'\0'}[address]
        with patch.object(controls,'read_registers',side_effect=read),patch.object(controls,'send_write_ack',side_effect=lambda *a,**kw:events.append(('ack',a[2]))),patch.object(controls,'send_write') as blind:
            self.assertEqual(controls.execute(session,'release',{'id':1})['torque'],0)
        blind.assert_not_called()
        self.assertEqual(events,[('read',3),('read',8),('ack',40),('read',40)])

    def test_source_enable_finishes_ack_before_readback(self):
        raw=bytearray(87);raw[3:6]=bytes((9,3,1));raw[8]=1
        raw[11:13]=(4095).to_bytes(2,'little');raw[55]=1
        raw[56:58]=(2048).to_bytes(2,'little');events=[]
        uid='12'*12
        session=SimpleNamespace(serial=object(),selected=1,scanning=[],devices={1:{
            'native_settings_persistence':'ram_until_explicit_save','source_firmware':{'version':'0.5.18'}}})
        def read(port,node,address,length,**kw):
            events.append(('read',address))
            if address==0xA0:return b'FW1\0'+bytes.fromhex(uid)+bytes(28)
            return bytes(raw[address:address+length])
        def ack(port,node,address,payload,*,timeout):
            events.append(('ack',address,timeout));raw[address:address+len(payload)]=payload
        with patch.object(controls,'read_registers',side_effect=read),patch.object(controls,'send_write_ack',side_effect=ack),patch.object(controls,'send_write') as blind:
            result=controls.execute(session,'hold',{'id':1,'speed':400,'uid':uid})
        blind.assert_not_called();self.assertEqual(result['torque'],1)
        self.assertEqual(events,[('read',0),('read',0xA0),('ack',46,.065),('read',46),('ack',42,.065),('read',42),('ack',40,1.0),('read',40)])

if __name__=='__main__':unittest.main()
