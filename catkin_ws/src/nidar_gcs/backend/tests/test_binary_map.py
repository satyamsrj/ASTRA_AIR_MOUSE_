import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from app.main import encode_binary_map_frame  # noqa: E402


class BinaryMapEncodingTest(unittest.TestCase):
    def test_rle_round_trip(self):
        frame = encode_binary_map_frame({
            "meta": {
                "width": 4,
                "height": 3,
                "resolution": 0.25,
                "originX": -2.0,
                "originY": -1.5,
            },
            "encoding": "rle",
            "rle": [-1, 5, 0, 4, 100, 3],
            "timestamp": 123456.5,
        })
        self.assertEqual(len(frame), 32 + 12)
        magic, w, h, res, ox, oy, ts = struct.unpack_from("<4sIIfffd", frame, 0)
        self.assertEqual(magic, b"NMAP")
        self.assertEqual((w, h), (4, 3))
        self.assertAlmostEqual(res, 0.25, places=4)
        self.assertAlmostEqual(ox, -2.0, places=4)
        self.assertAlmostEqual(oy, -1.5, places=4)
        self.assertAlmostEqual(ts, 123456.5, places=3)
        cells = list(struct.unpack_from("<12b", frame, 32))
        self.assertEqual(cells, [-1] * 5 + [0] * 4 + [100] * 3)

    def test_raw_array_round_trip(self):
        frame = encode_binary_map_frame({
            "meta": {"width": 2, "height": 2, "resolution": 0.1, "originX": 0.0, "originY": 0.0},
            "data": [-1, 0, 75, 100],
            "timestamp": 42.0,
        })
        self.assertEqual(len(frame), 32 + 4)
        cells = list(struct.unpack_from("<4b", frame, 32))
        self.assertEqual(cells, [-1, 0, 75, 100])


if __name__ == "__main__":
    unittest.main()
