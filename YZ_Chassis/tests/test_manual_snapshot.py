from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'/'dm_review'))
from manual_snapshot import snapshot


class StopRecord(unittest.TestCase):
    def setUp(self):
        self.raw = r = bytearray(252)
        r[16:18] = bytes([16, 13])
        struct.pack_into('<II', r, 20, 301612421, 301110665)
        struct.pack_into('<4I2H', r, 40, 301612862, 301613226, 301480862, 301529280, 28736, 47431)
        struct.pack_into('<2H', r, 76, 28736, 47322)
        struct.pack_into('<2I', r, 88, 162, 162)
        r[96:102] = bytes([3,3,3,3,16,0])
        r[104] = r[106] = 1
        r[246:248] = bytes([27,27])

    def test_fault_and_incomplete_cleanup(self):
        d = snapshot(self.raw)
        self.assertEqual(d['first_reason'], 13)
        self.assertTrue(d['stop_deadline_reached'])
        self.assertEqual(d['pending'], ['停稳证据不足', 'RID9 恢复未确认'])
        self.assertEqual(d['axes'][5]['net_codes'], 0)
        self.assertEqual(d['axes'][6]['net_codes'], 109)
        self.assertEqual(d['axes'][6]['last_code_change_after_disable_us'], 418615)

    def test_wrap_and_partial_restore(self):
        struct.pack_into('<II', self.raw, 20, 2000, 0xfffffff0)
        self.raw[246] = 32
        self.raw[101] = 1
        d = snapshot(self.raw)
        self.assertEqual(d['elapsed_to_last_cycle_us'], 2016)
        self.assertFalse(d['axes'][5]['restore_unconfirmed'])
        self.assertTrue(d['axes'][6]['restore_unconfirmed'])
        self.assertFalse(d['motion_permitted'])

    def test_post_off_ring(self):
        r = self.raw
        r[16:18] = bytes([1, 1])
        r[105] = r[109] = 1
        r[101] = 3
        r[246:248] = bytes([32, 6])
        struct.pack_into('<II', r, 40, 301600000, 301600400)
        struct.pack_into('<4H', r, 60, 2047, 2048, 2047, 2048)
        struct.pack_into('<H', r, 70, 47431)
        struct.pack_into('<H', r, 74, 47432)
        struct.pack_into('<32H', r, 112, *([28736]*32))
        struct.pack_into('<32H', r, 176, *([2047]*32))
        struct.pack_into('<3H', r, 240, 28736, 28736, 28736)
        d = snapshot(r, after_off=True)
        self.assertFalse(d['stop_deadline_reached'])
        self.assertFalse(d['pending'])
        self.assertFalse(d['motion_permitted'])
        r[17] = r[109] = 0
        r[111] = 1
        self.assertEqual(snapshot(r, after_off=True)['first_reason'], 0)
        struct.pack_into('<II', r, 20, 2006000, 0)
        struct.pack_into('<II', r, 40, 1999500, 1999900)
        self.assertFalse(snapshot(r, after_off=True)['stop_deadline_reached'])
        struct.pack_into('<I', r, 44, 2000000)
        self.assertTrue(snapshot(r, after_off=True)['stop_deadline_reached'])
        for offset in (70, 98, 99, 101, 105, 111, 122, 186, 246, 248, 250):
            invalid = r.copy()
            invalid[offset] ^= 1
            with self.subTest(offset=offset), self.assertRaises(ValueError):
                snapshot(invalid, after_off=True)

    def test_invalid(self):
        self.raw[17]=14
        self.assertEqual(snapshot(self.raw)['first_reason'],14)
        for i,v in ((16,1),(17,15),(96,4),(246,33),(247,0)):
            r = self.raw.copy()
            r[i] = v
            with self.assertRaises(ValueError):
                snapshot(r)
        with self.assertRaises(ValueError):
            snapshot(self.raw[:-1])


if __name__ == '__main__':
    unittest.main()
