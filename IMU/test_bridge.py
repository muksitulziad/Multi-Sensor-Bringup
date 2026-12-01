"""Host-side transport and angle checks using synthetic samples."""
import math
import unittest
import zlib

from bridge import Decoder, FRAME, MAGIC, angles


def packet(q=(0, 0, 0, 1)):
    raw = FRAME.pack(MAGIC, 9, 10000, *q, 0, 0, 0, 0, 0, 9.81,
                     3, 2, 1, 0, 0, 0, 0)
    return raw[:-4] + zlib.crc32(raw[:-4]).to_bytes(4, "little")


class TransportTests(unittest.TestCase):
    def test_fragmented_corrupt_stream(self):
        raw = packet()
        damaged = bytearray(raw)
        damaged[20] ^= 1
        decoder = Decoder()
        self.assertEqual(list(decoder.feed(b"boot" + damaged + raw[:8])), [])
        result = list(decoder.feed(raw[8:] + raw))
        self.assertEqual(len(result), 2)
        self.assertEqual(decoder.errors, 1)
        self.assertAlmostEqual(result[0][12], 9.81, places=4)

    def test_invalid_quaternions(self):
        for q in [(0, 0, 0, 0), (math.nan, 0, 0, 1)]:
            self.assertEqual(list(Decoder().feed(packet(q))), [])

    def test_angles(self):
        self.assertEqual(angles(0, 0, 0, 1), (0, 0, 0))
        for axis in range(3):
            q = [0, 0, 0, math.sqrt(0.5)]
            q[axis] = q[3]
            for i, angle in enumerate(angles(*q)):
                if axis != 1 or i == 1:  # yaw and roll are singular at pitch=90
                    self.assertAlmostEqual(angle, 90 if i == axis else 0, places=5)


if __name__ == "__main__":
    unittest.main()
