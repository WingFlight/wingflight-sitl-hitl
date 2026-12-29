"""The parts of the flight simulator (sitl/fly.py) that need no firmware: its process, and the
folder with the settings."""
import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sitl"))
import firmware  # noqa: E402
import fly  # noqa: E402


class Boot(unittest.TestCase):
    """A firmware that is put away while it still boots."""

    def boot(self, seconds, patience):
        """shutdown() during the first start, which takes this long -> (names started, s it took)"""
        started = []

        popen = subprocess.Popen

        def start_sitl(command, **_):
            started.append(command[0])
            running.set()
            self.proc = popen([sys.executable, "-c", "import time; time.sleep(%f)" % seconds])
            return self.proc

        running = threading.Event()
        with tempfile.TemporaryDirectory() as d, mock.patch.object(firmware.subprocess, "Popen", start_sitl):
            fw = firmware.Firmware("elf", d, [])
            fw.patience = patience
            fw.boot()
            self.assertTrue(running.wait(5))
            start = time.monotonic()
            fw.shutdown()
            self.assertFalse(fw._thread.is_alive() or fw.ready or os.path.exists(fw.configured))
        self.assertIsNotNone(self.proc.poll())
        return started, time.monotonic() - start

    def test_nothing_starts_after_shutdown(self):
        self.assertEqual(self.boot(1.0, 20.0)[0], ["elf"])

    def test_one_that_hangs_is_killed(self):
        started, took = self.boot(60.0, 0.2)
        self.assertEqual(started, ["elf"])
        self.assertLess(took, 10.0)


class Sticks(unittest.TestCase):

    def test_channels(self):
        """AETR1234 in us: + is roll right, stick forward (nose down), nose right, throttle up."""
        self.assertEqual(fly.channels((0, 0, 0, -1), (0, 0, 0)), (1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000))
        self.assertEqual(fly.channels((1, -1, 0.5, 1), (1, 2, 1), hold=True), (2000, 1000, 2000, 1750, 2000, 2000, 1500, 2000))

    def test_every_position_has_its_mode(self):
        """The middle of each switch position lies in the ranges that its CLI commands give."""
        for name, setup in fly.AIRCRAFT.items():
            cfg = fly.jb.parse_args(["--aircraft", name])
            aux = [tuple(map(int, c.split()[2:6])) for c in fly.commands_for(setup, cfg) if c.startswith("aux ")]
            for channel, positions in ((1, [(box,) for _, box in fly.MODES]), (2, [boxes for _, boxes in setup["extra"]["positions"]])):
                for us, boxes in zip(fly.POSITIONS_US, positions):
                    on = {box for box, ch, lo, hi in aux if ch == channel and lo <= us < hi}
                    self.assertEqual(on, set(boxes), (name, channel, us))


class Settings(unittest.TestCase):

    def test_one_simulator_per_folder(self):
        with tempfile.TemporaryDirectory() as d:
            folder = os.path.join(d, "work")
            first = fly.claim(folder)
            self.assertIsNotNone(first)
            self.assertIsNone(fly.claim(folder))
            first.close()
            again = fly.claim(folder)
            self.assertIsNotNone(again)
            again.close()


if __name__ == "__main__":
    unittest.main()
