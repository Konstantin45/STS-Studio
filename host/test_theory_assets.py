import hashlib
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0,str(Path(__file__).resolve().parent))
import studio


class TheoryAssetsTests(unittest.TestCase):
    def test_fixed_image_routes_preserve_the_licensed_originals_without_a_device_or_server(self):
        handler=object.__new__(studio.Handler)
        handler.local=Mock(return_value=True)
        handler.reply=Mock()
        for name,expected in (
            ('cascade','602ca9bd7915c7528ce59964644d592b6b7bb6351612dbeb902e031bb282501b'),
            ('full','b7a265a4cffc8a4a35a3efa801980b6f2b4f3ae734d548a26e970f171c182d36')):
            handler.path='/assets/servoproject/'+name+'-control-loop.png'
            handler.do_GET()
            status,raw,mime=handler.reply.call_args.args
            self.assertEqual((status,mime),(200,'image/png'))
            self.assertEqual(hashlib.sha256(raw).hexdigest(),expected)
        for name in ('/assets/servoproject/missing.png','/assets/servoproject/../../../studio.py'):
            handler.path=name;handler.do_GET()
            self.assertEqual(handler.reply.call_args.args[0],404)


if __name__=='__main__':unittest.main()
