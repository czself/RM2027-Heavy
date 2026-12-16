"""Host-only tests for batch checking, intentionally never invoke the device runner."""
from copy import deepcopy
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools/dm_id'))
from dm_id import decode, inventory, mapping, sequence, TAIL, WORDS


class Report(unittest.TestCase):
    def setUp(self):
        self.data = [0] * WORDS
        self.data[:3] = [0x59445a31, 1, 1]
        self.data[6] = 35
        self.data[8] = 7
        self.data[14:23] = [1, 7, 0, 0x30323037, 1,
                            *struct.unpack('<3I', struct.pack('<3f', 12.5, 10, 28)), 3]
        self.data[TAIL:TAIL+2] = [1, 1]
        self.data[TAIL+10] = 824
        self.data[TAIL+12] = 852
        self.data[TAIL+14] = 4096
        self.data[-1] = 3027

    def read(self):
        return decode(struct.pack(f'<{WORDS}I', *self.data))

    def test_readback(self):
        s = self.read()
        self.assertEqual(inventory(s, 1, 1)[7], dict(bus=1, id=7, master=0,
                         version=0x30323037, mode=1, pmax=12.5, vmax=10., tmax=28., valid=3))
        self.assertIsNone(s['after'])
        self.assertTrue(s['buses'][0]['loopback'])
        self.assertEqual(s['buses'][0]['samples'], 4096)
        self.assertEqual(s['buses'][0]['tx_low'], 824)
        self.assertEqual(s['buses'][0]['rx_low'], 852)
        self.assertEqual(s['buses'][1]['samples'], 0)

    def test_incomplete_or_invalid(self):
        for idx, value in [(0, 0), (1, 0), (1, 13), (2, 31)]:
            original = self.data[idx]
            self.data[idx] = value
            with self.assertRaises(RuntimeError):
                self.read()
            self.data[idx] = original
        self.data[19] = 0x7fc00000
        self.assertIsNone(self.read()['before'][0]['pmax'])
        self.data[10] = 4
        with self.assertRaises(ValueError):
            inventory(self.read(), 1, 1)


class Group(unittest.TestCase):
    def setUp(self):
        self.scan = {'status': 'scanned', 'buses': [{'tx_ok': 32, 'tx_fail': 0}],
                     'errors': 0, 'before': [
                         dict(bus=1, id=i, master=0, version=17, mode=1, valid=3)
                         for i in range(1, 5)]}
        self.pairs = mapping(['1=5', '2=6', '3=7', '4=8'])
        self.log = []

    def execute(self, req):
        self.log.append(req)
        result = deepcopy(self.scan['before'][req['OLD']-1])
        result['id'] = req['NEW']
        return {'status': 'changed', 'store_ack': True, 'after': result,
                'errors': 0, 'buses': [{'tx_fail': 0}]}

    def test_four(self):
        result = sequence(self.scan, 1, 4, self.pairs, self.execute)
        self.assertEqual(len(result), 4)
        self.assertEqual([m['MASK'] for m in self.log], [30, 60, 120, 240])
        self.assertEqual([m['MST'] for m in self.log], [0, 0, 0, 0])

    def test_unchanged(self):
        pairs = mapping(['1=1', '2=6', '3=3', '4=8'])
        result = sequence(self.scan, 1, 4, pairs, self.execute)
        self.assertEqual(len(result), 4)
        self.assertEqual([m['NEW'] for m in self.log], [6, 8])

    def test_duplicate_and_bad_address(self):
        for table in [['1=5', '1=7'], ['1=5', '2=5'], ['1=0'], ['1=16'], ['1=;']]:
            with self.assertRaises(ValueError):
                mapping(table)

    def test_preflight(self):
        for case in ('short', 'duplicate', 'bad', 'errors', 'occupied', 'master', 'silent'):
            scan = deepcopy(self.scan)
            pairs = self.pairs.copy()
            if case == 'short':
                scan['before'].pop()
            if case == 'duplicate':
                scan['before'][3]['id'] = 3
            if case == 'bad':
                scan['before'][3]['valid'] = 2
            if case == 'errors':
                scan['errors'] = 1
            if case == 'occupied':
                pairs[3] = (4, 1)
            if case == 'master':
                scan['before'][1]['master'] = 8
            if case == 'silent':
                scan['buses'][0]['tx_fail'] = 1
            with self.assertRaises(ValueError):
                sequence(scan, 1, 4, pairs, self.execute)
            self.assertEqual(self.log, [])

    def test_stop_on_failure(self):
        def fail(req):
            out = self.execute(req)
            if len(self.log) == 2:
                out['store_ack'] = False
                out['status'] = 'store_unconfirmed'
            return out

        result = sequence(self.scan, 1, 4, self.pairs, fail)
        self.assertEqual(len(result), 2)
        self.assertEqual([m['NEW'] for m in self.log], [5, 6])

    def test_reject_false_success_on_last_device(self):
        for field in ('store_ack', 'missing', 'valid', 'id', 'master', 'mode', 'bus',
                      'version', 'errors', 'tx_fail', 'already_set'):
            def fail(req):
                out = self.execute(req)
                if req['NEW'] == 8:
                    if field == 'store_ack':
                        out[field] = False
                    elif field == 'missing':
                        out['after'] = None
                    elif field == 'errors':
                        out[field] = 1
                    elif field == 'tx_fail':
                        out['buses'][0][field] = 1
                    elif field == 'already_set':
                        out['status'] = field
                    else:
                        out['after'][field] += 1
                return out

            with self.subTest(field=field):
                result = sequence(self.scan, 1, 4, self.pairs, fail)
                self.assertEqual(result[-1]['status'], 'verify_failed')

    def test_prevent_duplicate_targets_before_first_write(self):
        with self.assertRaises(ValueError):
            sequence(self.scan, 1, 4, [(1, 5), (2, 6), (3, 7), (4, 7)], self.execute)
        self.assertEqual(self.log, [])


if __name__ == '__main__':
    unittest.main()
