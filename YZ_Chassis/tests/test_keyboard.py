"""Run desktop input through the real firmware decoder and the offline CAN plant."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from keyboard import Controls, Dap, Simulation, encode, probe_for

LIBRARY = sys.argv.pop(1)


class Keyboard(unittest.TestCase):
    def start(self, profile=0):
        self.s = Simulation(LIBRARY)
        self.c = Controls()
        self.c.press(str(profile + 1), True)
        self.advance(8)
        self.assertEqual(self.c.stage, 1)
        self.c.press("t", True)
        self.advance(10)
        self.assertEqual(self.c.stage, min(5, 3 + profile))

    def advance(self, count):
        for _ in range(count):
            status = self.c.frame(self.s)
            self.assertNotEqual(status & 255, 16, f"reason {(status >> 8) & 255}")

    def test_drive(self):
        for key, index, sign in (("w", 0, 1), ("s", 0, -1), ("a", 1, 1), ("d", 1, -1),
                                 ("q", 2, 1), ("e", 2, -1)):
            self.start()
            self.c.press(key, True)
            self.advance(30)
            self.assertEqual(self.s.values[index], 0)
            self.c.press("space", True)
            self.advance(100)
            displacement = sign * self.s.values[index]
            self.assertGreater(displacement, .10)
            self.assertLess(displacement, .20 if index < 2 else .40)
            self.c.stop()
            self.advance(1)
            self.assertEqual(self.s.values[7], 0)
            self.assertEqual(self.c.stage, 1)

    def test_speed_mouse_and_manual(self):
        distances = []
        for key in ("control_l", "", "shift_l"):
            self.start()
            self.c.keys = {"space", key, "w", "a"}
            self.advance(100)
            self.assertAlmostEqual(self.s.values[0], self.s.values[1], delta=.005)
            distances.append(self.s.values[0])
        self.assertLess(distances[0], distances[1])
        self.assertLess(distances[1], distances[2])
        for direction in (-1, 1):
            self.start()
            self.c.keys = {"space"}
            self.c.mouse = 0
            for _ in range(40):
                self.c.dx = 100 * direction
                self.advance(1)
            self.assertEqual(self.c.dx, 0)
            self.assertLess(direction * self.s.values[2], -.10)
            self.c.mouse = None
            self.advance(70)
            self.assertEqual(self.c.filtered_dx, 0)
            yaw = self.s.values[2]
            self.advance(20)
            self.assertAlmostEqual(yaw, self.s.values[2], delta=.005)
        self.start(1)
        initial = self.s.values[3]
        self.c.keys = {"space", "r", "w"}
        self.advance(30)
        extended = self.s.values[3]
        self.assertLess(extended, initial - .05)
        self.assertGreater(self.s.values[0], .005)
        self.c.keys = {"space", "f"}
        self.advance(20)
        self.assertGreater(self.s.values[3], extended + .03)

    def test_interlocks(self):
        self.start()
        self.c.stop()
        self.c.press("w", True)
        self.advance(2)
        self.c.press("t", True)
        self.assertFalse(self.c.armed)
        seq = self.c.seq
        self.assertEqual(self.s.send(encode(seq + 1, 0, True, ["w"])) & 255, 16)
        self.start()
        seq = self.c.seq
        self.assertEqual(self.s.send(encode(seq + 1, 4, True)) & 255, 16)
        self.start()
        self.assertEqual(self.s.send(encode(self.c.seq + 2, 0, True)) & 255, 16)
        self.start()
        seq = self.c.seq + 1
        word = encode(seq, 0, True, ["space", "w"])
        for _ in range(6):
            self.assertEqual(self.s.send(word) & 255, 3)
        self.assertEqual(self.s.send(word) & 255, 16)
        self.assertEqual(self.s.values[7], 0)
        self.assertEqual(self.s.send(encode(seq + 1, 0, True)) & 255, 16)
        self.assertEqual(self.s.send(encode(seq + 2)) & 255, 1)
        self.assertEqual(self.s.send(encode(seq + 3, 0, True)) & 255, 3)

    def test_only_200(self):
        controls = Controls()
        controls.press("5", False)  # wheel-only firmware
        self.assertEqual(controls.profile, 0)
        for profile in (2, 3):
            controls.press(str(profile + 1), True)
            self.assertEqual(controls.profile, 0)
            with self.assertRaises(ValueError):
                encode(1, profile)
            self.start(4)
            self.assertFalse(self.s.lib.yz_keys_init(profile))
            # Bypass the new desktop encoder, as an old client could.
            old = encode(self.c.seq + 1, 0, True, ["space"]) | (profile << 12)
            self.assertEqual(self.s.send(old) & 255, 16)
            self.assertEqual(self.s.values[7], 0)

    def test_step_200(self):
        self.start(4)
        self.c.press("space", True)
        self.advance(15)
        self.c.keys.clear()
        self.advance(8)
        self.assertEqual(self.c.stage, 6)
        self.c.press("space", True)
        for stage, sensor in ((10, 5), (14, 6)):
            for _ in range(600):
                if self.c.stage == stage:
                    break
                self.advance(1)
            self.assertEqual(self.c.stage, stage)
            self.advance(40)  # held through the stop must never confirm
            self.assertEqual(self.c.stage, stage)
            self.assertTrue(self.s.values[sensor])
            self.c.keys.clear()
            self.advance(14)
            self.c.press("space", True)
            self.advance(2)
            self.assertEqual(self.c.stage, stage + 1)
        self.assertEqual(self.c.stage, 15)
        self.assertTrue(self.s.values[6])


class Transport(unittest.TestCase):
    def test_up_first_requires_own_image(self):
        words = [0x594b3304, 0, 0]
        target = SimpleNamespace(read_memory_block32=lambda a, n: words)
        link = Dap(target, 0x20001234, False, 'up')
        self.assertEqual(link.fixed, 1)
        for role in ('free', 'load', 'step', None):
            with self.assertRaises(RuntimeError):
                Dap(target, 0x20001234, False, role)
        words[0] = 0x594b3301
        with self.assertRaises(RuntimeError):
            link.check()

    def test_probe(self):
        a, b = (SimpleNamespace(unique_id=u) for u in ("ABC2834", "XYZ2834"))
        self.assertIs(probe_for([a, b], "abc2834"), a)
        for tail in ("2834", "9999", ""):
            with self.assertRaises(ValueError):
                probe_for([a, b], tail)

    def test_dap(self):
        writes = []
        words = [0x594b3204, 0, 0]
        target = SimpleNamespace(read_memory_block32=lambda a, n: words,
                                 write32=lambda a, w: writes.append((a, w)), flush=lambda: None)
        link = Dap(target, 0x20001234, False)
        link.send(encode(1))
        self.assertEqual(writes, [(0x20001238, 1 << 24)])
        with self.assertRaises(RuntimeError):
            link.send(encode(2, 0, True))  # no acknowledgement
        words[2] = 1 << 24
        with self.assertRaises(RuntimeError):
            link.send(encode(2, 0, True))  # no SA permission
        words[2] |= 3 << 20
        with self.assertRaises(RuntimeError):
            link.send(encode(2, 1, True))
        link.send(encode(2, 0, True))
        words[0] = 0
        with self.assertRaises(RuntimeError):
            link.send(encode(3))
        self.assertEqual(len(writes), 2)


if __name__ == "__main__":
    unittest.main()
