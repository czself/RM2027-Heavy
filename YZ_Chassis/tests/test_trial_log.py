"""Round-trip both C trial formats, including the uint32 clock rollover."""

import csv
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


SPEED, CASCADE = sys.argv[1:]
DECODER = Path(__file__).resolve().parents[1] / "tools/wheel_trial/decode.py"


class LogTest(unittest.TestCase):
    def convert(self, raw, valid=True):
        with tempfile.TemporaryDirectory() as folder:
            report = Path(folder) / "report.bin"
            report.write_bytes(raw)
            proc = subprocess.run([sys.executable, "-B", str(DECODER), str(report)],
                                  capture_output=True, text=True)
        if not valid:
            self.assertNotEqual(proc.returncode, 0)
            self.assertFalse(proc.stdout)
            return
        self.assertEqual(proc.returncode, 0, proc.stderr)
        return list(csv.DictReader(proc.stdout.splitlines()))

    def test_capture(self):
        for test, mode in ((SPEED, "speed"), (CASCADE, "cascade")):
            raw = subprocess.check_output([test, "--sample"])
            rows = self.convert(raw)
            self.assertEqual({row["mode"] for row in rows}, {mode})
            self.assertEqual({int(row["direction"]) for row in rows}, {1, 2, 3, 4})
            self.assertGreater(int(rows[0]["ms"]), int(rows[-1]["ms"]))
            self.assertEqual(len(rows), 4 * int.from_bytes(raw[120:124], "little"))
            self.assertLessEqual(max(abs(int(row["command_raw"])) for row in rows), 980)
            for i in range(1, 5):
                errors = [r["error_urad"] for r in rows if int(r["id"]) == i and r["stage"] == "5"]
                self.assertTrue(errors)
                if mode == "cascade":
                    self.assertGreater(max(map(int, errors)), 0)
                    self.assertLess(min(map(int, errors)), 0)
                else:
                    self.assertEqual(set(errors), {""})
            self.convert(raw[:319], False)
            self.convert(raw[:340], False)
            self.convert(b"oops" + raw[4:], False)
            self.convert(raw[:120] + b"\xff" * 4 + raw[124:], False)


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])
