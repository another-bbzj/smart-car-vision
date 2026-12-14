import binascii
import importlib.util
from pathlib import Path
import struct
import unittest

spec = importlib.util.spec_from_file_location('vision_link', Path(__file__).resolve().parents[1] / 'Tools/vision_link.py')
link = importlib.util.module_from_spec(spec)
spec.loader.exec_module(link)

class VisionWireTests(unittest.TestCase):
    def test_crc_and_wire_layout(self):
        self.assertEqual(binascii.crc_hqx(b'123456789', 0xffff), 0x29b1)
        data = link.frame(1, 1, 123, link.track_payload(valid_mask=15, confidence=900, lateral_mm=50, heading_mrad=100, curvature_milli=20, element=6, distance_mm=80), 30)
        self.assertEqual(len(data), 32)
        self.assertEqual(data[:14], bytes.fromhex('a5 5a 01 01 00 10 00 01 00 00 00 7b 00 1e'))
        self.assertEqual(struct.unpack('>H', data[-2:])[0], binascii.crc_hqx(data[2:-2], 0xffff))

    def test_invalid_fields(self):
        for args in [dict(confidence=1001), dict(tag_id=8), dict(heading_mrad=4000), dict(valid_mask=16), dict(element=10)]:
            with self.assertRaises(ValueError): link.track_payload(**args)
        self.assertEqual(link.track_payload(element=9)[10], 9)
        with self.assertRaises(ValueError): link.tile_payload(0, [7] * 9)
        with self.assertRaises(ValueError): link.frame(1, 0, 123, link.track_payload(), 201)

    def test_estimated_curvature_flag(self):
        self.assertEqual(link.track_payload(valid_mask=20)[:2], b'\x00\x14')

    def test_track_curvature_v2_v3(self):
        v2 = link.track_payload(valid_mask=4 | 32, curvature_milli=1500,
                                track_curvature_milli=800)
        self.assertEqual(len(v2), 16)
        self.assertEqual(struct.unpack('>h', v2[14:16])[0], 800)
        f2 = link.frame(1, 1, 123, v2, 0, 2)
        self.assertEqual((len(f2), f2[2], f2[4:6]), (32, 2, b'\x00\x10'))

        v3 = link.track_payload(valid_mask=4 | 32 | 64, curvature_milli=1500,
                                track_curvature_milli=800, far_curvature_milli=3000)
        self.assertEqual(len(v3), 18)
        self.assertEqual(struct.unpack('>h', v3[16:18])[0], 3000)
        f3 = link.frame(1, 2, 123, v3, 0, 3)
        self.assertEqual((len(f3), f3[2], f3[4:6]), (34, 3, b'\x00\x12'))

        # 远端曲率可以不带赛道曲率（F407 只把它用于速度规划）。
        v_far_only = link.track_payload(valid_mask=4 | 64, far_curvature_milli=1200)
        self.assertEqual(len(v_far_only), 18)

        with self.assertRaises(ValueError): link.frame(1, 1, 123, v2, 0, 3)
        with self.assertRaises(ValueError): link.frame(1, 1, 123, v3, 0, 2)
        with self.assertRaises(ValueError): link.track_payload(valid_mask=4, far_curvature_milli=100)
        with self.assertRaises(ValueError): link.track_payload(valid_mask=4 | 64, far_curvature_milli=20001)

    def test_sender_session_and_sequence_wrap(self):
        class Port:
            def __init__(self): self.frames = []
            def write(self, data): self.frames.append(data); return len(data)
        port = Port(); sender = link.VisionSender(port, 123)
        sender.hello(); sender.sequence = 65535; sender.send_track()
        self.assertEqual(port.frames[0][3], 0)
        self.assertEqual(port.frames[1][6:8], b'\0\0')
        sender.send_tile(2, [0] * 9)
        self.assertEqual(port.frames[2][14], 2)

if __name__ == '__main__': unittest.main()
