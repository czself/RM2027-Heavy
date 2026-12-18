"""Synthetic RAM replay, no debugger or CAN access."""
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
import io
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools/dm_id'))
import dm_id as cli
import dm_pose
from dm_joint import assess


def fixture():
    a = [0] * 378
    a[:3] = [0x59445a31, 1, 4]
    a[6], a[8], a[cli.TAIL], a[cli.TAIL+1] = 50, 28, 1, 1
    a[309] = 3000
    a[310:322] = [91, 41, 0, 0, 0, 3, 0, 568, 1200000, 0, 0, 0]
    for n in range(4):
        limits = (12.5, 30, 10) if n < 2 else (12.5, 10, 28)
        raw = struct.unpack('<3I', struct.pack('<3f', *limits))
        a[14+9*n:23+9*n] = [1, 5+n, 0, 0x30323037, 1, *raw, 3]
        payload = struct.pack('>HhhBB', 8191, -1234, -91, 20+n, 0)
        a[322+7*n:329+7*n] = [1204, 450, 1199450, 1240, *struct.unpack('<II', payload), 1400]
    return struct.pack('<378I', *a)


class Checks(unittest.TestCase):
    def test_relative_leg(self):
        for axis,ground,hanging,span in ((7,33968,37505,77.307993),(8,30141,26521,79.122119)):
            self.assertEqual(dm_pose.relative_leg(axis,ground)['extension_deg'],0)
            end=dm_pose.relative_leg(axis,hanging)
            self.assertAlmostEqual(end['extension_deg'],span,places=6)
            self.assertTrue(end['within_observed_span'])
            side=1 if axis==7 else -1
            self.assertEqual(dm_pose.relative_leg(axis,ground+100*side)['extension_codes'],100)
            self.assertFalse(dm_pose.relative_leg(axis,hanging+side)['within_observed_span'])
            self.assertLess(dm_pose.relative_leg(axis,ground-side)['extension_deg'],0)
        for axis,code in ((5,0),(7,-1),(8,65536),(7,float('nan'))):
            with self.assertRaises(ValueError):
                dm_pose.relative_leg(axis,code)

    def test_hanging_repeat(self):
        def observe(right):
            rows=[]
            for i in range(dm_pose.ROUNDS):
                for axis,code in ((5,39011),(6,34206),(7,37505),(8,right[i % len(right)])):
                    raw=struct.pack('>BH5B',axis,code,128,8,0,22,22)
                    rows.append(dict(id=axis,source=axis,status=0,valid=7,
                                     raw=raw.hex(),rad=(code/65535-.5)*25))
            result=dm_pose.leg_observation(rows)
            self.assertFalse(result['motion_permitted'])
            self.assertEqual(result['legs'][0]['state'],'hanging_reference')
            return result['legs'][1]
        for code in (26510,26516,26521,26522):
            self.assertEqual(observe([code])['state'],'hanging_reference')
        self.assertAlmostEqual(observe([26521])['to_hanging_deg'],.2404263274)
        self.assertEqual(observe([26523])['state'],'between_references')
        self.assertEqual(observe([26522,26523])['state'],'outside_or_uncertain')
        self.assertEqual(observe([26508])['state'],'outside_or_uncertain')
        self.assertEqual(observe([30141])['state'],'ground_reference')

    def test_pose(self):
        packet = bytearray()
        for i in range(dm_pose.ROUNDS):
            for motor in range(5, 9):
                raw = bytes([motor, 0x80, 0, 0x80, 0x08, 0, 22, 22])
                packet += struct.pack('<IIff8s', 100 + i*20000, 7, 0, .4, raw)
        packet += struct.pack('<5I', 15, 0, 0, 0, 0)
        packet += struct.pack('<I', 1800) * dm_pose.ROUNDS
        data = dm_pose.decode(packet)
        samples = data['pose']
        self.assertEqual(data['timeout_raw'], [0] * 4)
        self.assertTrue(all(r['stable'] for r in dm_pose.summarize(samples)))
        for k, v in (('valid', 0), ('source', 8), ('status', 1), ('status', 9), ('pm', .1),
                     ('xout', None), ('us', 50000), ('rad_s', .12), ('rad', -.2)):
            bad = deepcopy(samples)
            bad[0][k] = v
            self.assertFalse(dm_pose.summarize(bad)[0]['stable'], k)
        with self.assertRaises(ValueError):
            dm_pose.decode(packet[:-1])
        packet[8:12] = struct.pack('<f', float('nan'))
        self.assertIsNone(dm_pose.decode(packet)['pose'][0]['pm'])

    @patch('dm_id.subprocess.run', side_effect=AssertionError('unexpected hardware/tool access'))
    def test_pose_guards(self, _):
        args = ['pose', '--serial', 'X', '--pause-board', '--bus', '1']
        with redirect_stderr(io.StringIO()):
            for cmd in (args, args + ['--all-disabled', '--new', '6'],
                        args[:-1] + ['2', '--all-disabled']):
                with self.assertRaises(SystemExit):
                    cli.main(cmd)
        for params, joint in ((None, False), ({'OLD': 1}, True)):
            with self.assertRaises(ValueError):
                cli.compile_image(Path('.'), params, 1, joint=joint, pose=True)

    def setUp(self):
        self.data = cli.decode_joint(fixture())
        self.data.update(scan_bus=1, request=None)

    def test_complete(self):
        self.assertTrue(assess(self.data)['passed'])
        self.assertEqual(self.data['board_v_estimate'], cli.decode(fixture()[:1240])['board_v_estimate'])
        w = self.data['wheels']['ids'][3]
        self.assertEqual((w['id'], w['rpm'], w['current_raw'], w['temp_c']), ('0x204', -1234, -91, 23))
        for blob in (fixture()[:-1], fixture() + bytes(4)):
            with self.assertRaises(ValueError):
                cli.decode_joint(blob)

    def test_partial_and_bus_failure(self):
        r = self.data
        r['wheels']['ids'].pop()
        self.assertEqual(assess(r)['missing_wheels'], [4])
        r['wheels']['ids'] = []
        r['before'] = []
        r['buses'][0].update(tx_ok=0, tx_fail=4, rx=0, esr='0xa00053')
        r['mailbox'].update(attempts=4, arbitration_lost=0, tx_error=4, peak_retry=0,
                            last_terr_esr='0xa00053')
        verdict = assess(r)
        self.assertFalse(verdict['passed'])
        self.assertEqual(verdict['missing_dm'], [5, 6, 7, 8])
        self.assertIn('TERR 4', verdict['issues'][0])

    def test_never_pass_corruption(self):
        for path, key, value in (
            ((), 'errors', 1), ((), 'status', 'can_failed'), (('buses', 0), 'loopback', False),
            (('buses', 0), 'tx_fail', 1), (('buses', 0), 'rx', 27), (('buses', 0), 'tx_ok', 0),
            (('mailbox',), 'other', 1), (('mailbox',), 'timeout', 1), (('mailbox',), 'peak_retry', 9),
            (('before', 1), 'id', 5), (('before', 2), 'mode', 2), (('before', 0), 'master', 6),
            (('before', 3), 'vmax', 12), (('before', 1), 'pmax', float('nan')),
            (('before', 3), 'tmax', None), (('before', 2), 'valid', 1),
            (('wheels',), 'other_ids', 1), (('wheels',), 'overrun', 1), (('wheels',), 'invalid', 1),
            (('wheels',), 'duration_us', 1000000), (('wheels','ids',1), 'count', 900),
            (('wheels','ids',0), 'max_gap_us', 3800), (('wheels','ids',1), 'last_us', 1191000),
            (('wheels','ids',2), 'first_us', 3400), (('wheels','ids',2), 'id', '0x204'),
            (('wheels','ids',2), 'rpm', 10), (('wheels','ids',3), 'esc', 5),
        ):
            r = deepcopy(self.data)
            node = r
            for component in path:
                node = node[component]
            node[key] = value
            with self.subTest(key=key, value=value):
                self.assertFalse(assess(r)['passed'])
        for group in (self.data['before'], self.data['wheels']['ids']):
            group.append(group[0])
            self.assertFalse(assess(self.data)['passed'])
            group.pop()

    @patch('dm_id.subprocess.run', side_effect=AssertionError('unexpected hardware/tool access'))
    def test_offline_only(self, _):
        with tempfile.TemporaryDirectory() as folder, redirect_stderr(io.StringIO()):
            p = Path(folder) / 'joint.json'
            for expected in (0, 2):
                p.write_text(json.dumps(self.data))
                with redirect_stdout(io.StringIO()) as out:
                    self.assertEqual(cli.main(['check', '--from-json', str(p)]), expected)
                self.assertEqual(json.loads(out.getvalue())['assessment']['passed'], expected == 0)
                self.data['before'].pop()
            for args in (['check'], ['check', '--serial', 'X', '--pause-board', '--bus', '2'],
                         ['check', '--from-json', str(p), '--serial', 'X'],
                         ['scan', '--from-json', str(p)],
                         ['check', '--from-json', str(p), '--new', '6'],
                         ['check', '--bus', '1', '--serial', 'X', '--pause-board', '--old', '5']):
                with self.assertRaises(SystemExit):
                    cli.main(args)
            for params, bus in (({}, 1), (dict(NEW=6), 1), (None, None), (None, 2)):
                with self.assertRaises(ValueError):
                    cli.compile_image(Path(folder), params, bus, joint=True)
            with self.assertRaises(ValueError):
                assess({})


if __name__ == '__main__':
    unittest.main()
