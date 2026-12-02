import unittest
from unittest.mock import patch

import servo_update
from servoproject_archive import error_record
from test_maintenance import Loader


class LoaderContextTests(unittest.TestCase):
    def test_entry_middle_and_final_ack_errors_report_exact_boundary_without_replay(self):
        for phase,lost,acknowledged,reply in [('preamble',None,0,b'\x7f'),('block',2,1,b''),('block',3,2,b'')]:
            with self.subTest(lost=lost):
                wire=Loader(False,lost=lost)
                if phase=='preamble':
                    write=wire.write
                    def replace_preamble(data):
                        result=write(data)
                        if data==b'1fBVA':wire.data[:]=reply
                        return result
                    wire.write=replace_preamble
                with patch.object(servo_update.time,'sleep'),patch.object(servo_update,'_quiet_handoff'):
                    with self.assertRaises(OSError) as caught:servo_update.transfer(wire,1,bytes(192))
                context=caught.exception.transfer_context
                self.assertEqual(context,dict(phase=phase,begin_sent=phase=='block',acknowledged_blocks=acknowledged,
                    total_blocks=3,block=lost,reply_hex=reply.hex()))
                self.assertEqual(error_record(caught.exception)['chain'][0]['transfer_context'],context)
                self.assertIn('acknowledged_blocks='+str(acknowledged),' '.join(caught.exception.__notes__))
                if lost:self.assertEqual(wire.blocks.count(lost),1)
                if lost==3:self.assertIsInstance(caught.exception,servo_update.MissingFinalAck)

    def test_progress_callback_failure_follows_confirmed_ack(self):
        wire=Loader(False)
        failure=RuntimeError('UI callback failed')
        with patch.object(servo_update.time,'sleep'):
            with self.assertRaises(RuntimeError) as caught:
                servo_update.transfer(wire,1,bytes(192),lambda *_:(_ for _ in ()).throw(failure))
        self.assertIs(caught.exception,failure)
        self.assertEqual(failure.transfer_context,dict(phase='progress',begin_sent=True,
            acknowledged_blocks=1,total_blocks=3,block=1,reply_hex='06'))
        self.assertEqual(wire.blocks,[1])

    def test_invalid_image_is_identified_before_any_transport(self):
        with self.assertRaises(ValueError) as caught:servo_update.transfer(object(),1,b'')
        self.assertEqual(caught.exception.transfer_context,dict(phase='validation',begin_sent=False,
            acknowledged_blocks=0,total_blocks=None,block=None,reply_hex=''))


if __name__=='__main__':unittest.main()
