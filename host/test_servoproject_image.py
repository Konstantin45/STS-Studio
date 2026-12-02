import struct
import unittest
from unittest.mock import Mock
from host import servoproject_image as image,servoproject_slot as slot,servoproject_archive as archive
from host.test_servoproject_archive import application,body,native,UID


class ImageTests(unittest.TestCase):
    def test_bundle_is_raw_exact_region_with_separate_last_marker(self):
        bundle=image.prepare_bundle(application(),body(),native49=native(),generation=1)
        self.assertEqual(len(bundle.image),0x7800)
        self.assertEqual(bundle.image[:0x6400],application().padded)
        self.assertEqual(bundle.image[0x6400:],bundle.raw_slot)
        self.assertEqual(bundle.bulk_image[:-2],bundle.image[:-2])
        self.assertEqual(bundle.bulk_image[-2:],b'\xff\xff')
        self.assertEqual(bundle.image[-2:],struct.pack('<H',slot.MARKER))

    def test_loaded_setup_requires_exact_injected_calculator_before_any_io(self):
        model=body()+bytes(range(48));endpoint=Mock();provisioner=Mock();store=Mock()
        for calculator in (None,lambda _:bytes(48),lambda _:bytes(47)):
            with self.assertRaises(ValueError):
                archive.replace_profile(endpoint,model,native49=native(),application=application(model_bytes=4892),
                    provisioner=provisioner,expected_uid=UID,archives=store,setup_calculator=calculator)
        self.assertEqual(endpoint.mock_calls,[]);self.assertEqual(provisioner.mock_calls,[])
        self.assertEqual(store.mock_calls,[])
        calls=[]
        def calculator(base):calls.append(base);return bytes(range(48))
        bundle=image.prepare_bundle(application(model_bytes=4892),model,native49=native(),generation=1,
                                    setup_calculator=calculator)
        self.assertEqual(calls,[body()]);self.assertEqual(slot.decode(bundle.raw_slot)['body'],model)

    def test_bad_app_vectors_metadata_size_and_native_values_are_rejected(self):
        for app,build,size in ((b'', '12'*16,4844),(application().image,'bad',4844),
                (application().image,'12'*16,True),(application().image,'12'*16,4845),
                (bytes(0x6401),'12'*16,4844),(struct.pack('<II',0x20001008,0x08000009)+bytes(8),'12'*16,4844),
                (struct.pack('<II',0x20001000,0x08006401)+bytes(8),'12'*16,4844)):
            with self.assertRaises(ValueError):image.Application(app,build,size)
        for offset,value in ((0,0),(5,254),(6,8),(8,3),(33,5)):
            raw=bytearray(native());raw[offset]=value
            with self.assertRaises(ValueError):image.prepare_bundle(application(),body(),native49=bytes(raw),generation=1)
        with self.assertRaises(ValueError):
            image.prepare_bundle(application(model_bytes=4892),body(),native49=native(),generation=1)

    def test_resident_loader_vectors_and_fixed_cc_startup_are_required(self):
        raw=application().image
        for offset,value in ((0,0x20000ff8),(4,0x080000cd),(4,0x08007800),(0xcc,0xffffffff),(0xd0,0x20000ff8)):
            bad=bytearray(raw);struct.pack_into('<I',bad,offset,value)
            with self.subTest(offset=offset),self.assertRaises(ValueError):image.Application(bytes(bad),'12'*16,4844)
        pv=bytearray(raw)
        struct.pack_into('<HHH',pv,0xcc,0xb672,0x4801,0x4685)
        struct.pack_into('<I',pv,0xd4,0x20001000)
        image.validate_boot(bytes(pv))

    def test_nonzero_native_baud_is_rejected_before_any_endpoint_or_archive_io(self):
        for baud_index in (1,2,7,8,255):
            raw=bytearray(native());raw[6]=baud_index
            endpoint=Mock();provisioner=Mock();store=Mock()
            with self.subTest(baud_index=baud_index),self.assertRaisesRegex(ValueError,'fixed 1 Mbps'):
                archive.replace_profile(endpoint,body(),native49=bytes(raw),application=application(),
                    provisioner=provisioner,expected_uid=UID,archives=store)
            self.assertEqual(endpoint.mock_calls,[]);self.assertEqual(provisioner.mock_calls,[])
            self.assertEqual(store.mock_calls,[])


if __name__=='__main__':unittest.main()
