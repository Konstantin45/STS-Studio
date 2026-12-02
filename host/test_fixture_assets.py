from pathlib import Path
import sys
import unittest
from unittest.mock import Mock
import xml.etree.ElementTree as ET

sys.path.insert(0,str(Path(__file__).resolve().parent))
import studio


class FixtureAssetsTests(unittest.TestCase):
    def test_only_fixed_fixture_routes_serve_named_accessible_svg_without_device_or_server(self):
        handler=object.__new__(studio.Handler);handler.local=Mock(return_value=True);handler.reply=Mock()
        for name in ('drum','lever','clamped'):
            handler.path='/assets/fixture-'+name+'.svg';handler.do_GET()
            status,body,mime=handler.reply.call_args.args
            self.assertEqual((status,mime),(200,'image/svg+xml'))
            svg=ET.fromstring(body);ns={'svg':'http://www.w3.org/2000/svg'}
            self.assertTrue(svg.find('svg:title',ns).text);self.assertTrue(svg.find('svg:desc',ns).text)
            self.assertEqual(svg.attrib['role'],'img')
            self.assertIsNone(svg.find('.//svg:script',ns))
        handler.path='/assets/fixture-unknown.svg';handler.do_GET()
        self.assertEqual(handler.reply.call_args.args[0],404)


if __name__=='__main__':unittest.main()
