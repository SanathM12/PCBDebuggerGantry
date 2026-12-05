"""End-to-end tests against the firmware simulator (make sim in the firmware folder).

These run the real gantry, G-code console and joystick code on the host
through a pseudo-terminal, so they check the serial protocol, the probe
interlocks and the calibration math together. They take about a minute.
"""

import math
import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

from pcbdebugger.gantry_link import GantryError, GantryLink
from pcbdebugger.kicad_board import PadLibrary, load_pads
from pcbdebugger.planner import Calibration, Fiducial, PlannerError, ProbePlanner
from pcbdebugger.transform import BoardTransform

from .test_kicad_board import BOARD

HOST = Path(__file__).resolve().parents[1]
SIM = HOST.parent / "build" / "gantry-sim"
STEP_MM = 0.025
# Where the simulated board "really" lies on the bed.
TRUTH = BoardTransform(rotation_deg=3.0, offset_x=-60.0, offset_y=110.0, mirror_y=True)


@unittest.skipUnless(SIM.exists(), "run 'make sim' in the firmware folder first")
class SimulatorTest(unittest.TestCase):
    def setUp(self):
        self.sim = subprocess.Popen([SIM], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                    text=True)
        self.port = self.sim.stdout.readline().split()[-1]
        self.sim.stdout.close()
        self.tmp = tempfile.TemporaryDirectory()
        self.board_file = Path(self.tmp.name) / "board.kicad_pcb"
        self.board_file.write_text(BOARD)
        self.library = PadLibrary(load_pads(self.board_file))

    def tearDown(self):
        self.sim.kill()
        self.sim.wait()
        self.tmp.cleanup()

    def assertAt(self, link, xy):
        state = link.state()
        self.assertLessEqual(math.dist((state.x, state.y), xy), STEP_MM)

    def test_calibrate_with_button_then_probe_pads(self):
        with GantryLink(self.port, boot_wait=0.5) as link:
            planner = ProbePlanner(link, feed_mm_min=600)
            with self.assertRaises(GantryError) as raised:
                link.probe_down()
            self.assertEqual(raised.exception.reason, "not_homed")
            link.home()

            fiducials = []
            for spec in ("FID1", "R1:1"):
                pad = self.library.lookup(spec)
                link.move_to(*TRUTH.to_machine(pad.x, pad.y), 600)  # stands in for jogging
                link.clear_buttons()
                link.send_raw("!B")
                pressed = link.buttons.get(timeout=2)
                fiducials.append(Fiducial(pad, (pressed.x, pressed.y)))
            cal = planner.calibrate(fiducials)
            self.assertLess(cal.fit.max_residual, 2 * STEP_MM)

            r12 = self.library.lookup("R1:2")
            planner.move_to_pad(r12)
            self.assertAt(link, TRUTH.to_machine(r12.x, r12.y))
            planner.touchdown()
            self.assertTrue(link.state().probe_down)

            # The firmware refuses to drag a lowered probe, even by joystick.
            with self.assertRaises(GantryError) as raised:
                link.move_to(10, 10, 600)
            self.assertEqual(raised.exception.reason, "probe_down")
            before = link.state()
            link.send_raw("!J 1023 512")
            time.sleep(0.5)
            link.send_raw("!J 512 512")
            self.assertEqual((link.state().x, link.state().y), (before.x, before.y))

            # The planner lifts before moving on.
            fid = self.library.lookup("FID1")
            planner.move_to_pad(fid)
            self.assertFalse(link.state().probe_down)
            self.assertAt(link, TRUTH.to_machine(fid.x, fid.y))

            with self.assertRaisesRegex(PlannerError, "outside"):
                planner.move_to_pad(self.library.lookup('U"7:A1'))

    def test_stop_aborts_a_move_and_reports_it(self):
        with GantryLink(self.port, boot_wait=0.5) as link:
            link.home()
            errors = []

            def long_move():
                try:
                    link.move_to(90, 90, 300)
                except GantryError as exc:
                    errors.append(exc)

            mover = threading.Thread(target=long_move)
            mover.start()
            time.sleep(1.0)
            link.stop()
            mover.join(timeout=5)
            # The waiting move must see the abort, not the M112 "ok".
            self.assertEqual(len(errors), 1)
            self.assertTrue(errors[0].reason.startswith("stopped"), errors[0].reason)
            state = link.state()
            self.assertFalse(state.homed)
            self.assertLess(state.x, 90)

    def run_cli(self, *args, script):
        """Run the CLI, feeding (delay_s, text) steps; '!' steps go to the simulator."""
        cli = subprocess.Popen(
            [sys.executable, "-m", "pcbdebugger", "--port", self.port, "--board",
             str(self.board_file), *args],
            cwd=HOST, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True)
        side = os.open(self.port, os.O_WRONLY | os.O_NOCTTY)
        try:
            for delay, text in script:
                time.sleep(delay)
                if text.startswith("!"):
                    os.write(side, (text + "\n").encode())
                else:
                    cli.stdin.write(text + "\n")
                    cli.stdin.flush()
            output, _ = cli.communicate(timeout=60)
        finally:
            os.close(side)
        return output

    def test_cli_calibrates_with_joystick(self):
        cal = Path(self.tmp.name) / "cal.json"
        output = self.run_cli("--cal", str(cal), script=[
            (3, "home"),
            (4, "calibrate FID1 R1:1"),
            (1, "!J 1023 700"), (1.0, "!J 512 512"), (0.3, "!B"),
            (1, "!J 700 1023"), (0.5, "!J 512 512"), (0.3, "!B"),
            (1, "quit"),
        ])
        self.assertIn("Homed.", output)
        self.assertIn("Calibrated: rotation", output)
        self.assertTrue(cal.exists(), output)

    def test_cli_moves_and_touches_down_on_typed_pad(self):
        cal = Path(self.tmp.name) / "cal.json"
        Calibration(TRUTH, [Fiducial(self.library.lookup("FID1"), (0, 0))]).save(cal)
        output = self.run_cli("--cal", str(cal), script=[
            (3, "home"),
            (4, "R1:2"),
            (8, ""),
            (2, "status"),
            (1, "quit"),
        ])
        x, y = TRUTH.to_machine(120.0, 59.2)
        self.assertIn("Probe down on R1:2.", output)
        self.assertIn("probe=down", output)
        self.assertIn(f"X={round(x / STEP_MM) * STEP_MM:.3f}", output)


if __name__ == "__main__":
    unittest.main()
