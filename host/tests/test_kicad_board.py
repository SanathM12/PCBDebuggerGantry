import tempfile
import unittest
from pathlib import Path

from pcbdebugger.kicad_board import PadLibrary, PadNotFound, load_pads

BOARD = """(kicad_pcb (version 20241229) (generator "pcbnew")
  (footprint "Fiducial:Fiducial_1mm" (layer "F.Cu") (at 100 50)
    (property "Reference" "FID1" (at 0 -2 0) (layer "F.SilkS"))
    (pad "" smd circle (at 0 0) (size 1 1) (layers "F.Cu" "F.Mask")))
  (footprint "Resistor_SMD:R_0603" (layer "F.Cu") (at 120 60 90)
    (property "Reference" "R1" (at 0 0 90) (layer "F.SilkS"))
    (pad "1" smd roundrect (at -0.8 0 90) (size 0.8 0.95) (layers "F.Cu"))
    (pad "2" smd roundrect (at 0.8 0 90) (size 0.8 0.95) (layers "F.Cu")))
  (footprint "Old:Part" (layer "B.Cu") (at 10 20 180)
    (fp_text reference "U\\"7" (at 0 0) (layer "B.SilkS"))
    (pad "A1" thru_hole circle (at 1 2) (size 1 1) (drill 0.5) (layers "*.Cu")))
)
"""


class KicadBoardTest(unittest.TestCase):
    def setUp(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "test.kicad_pcb"
            path.write_text(BOARD)
            self.library = PadLibrary(load_pads(path))

    def test_single_pad_footprint_by_reference(self):
        pad = self.library.lookup("fid1")
        self.assertEqual((pad.x, pad.y, pad.side), (100.0, 50.0, "top"))

    def test_rotated_footprint(self):
        # 90 degrees counterclockwise on screen: local +X points up (-Y in KiCad).
        pad = self.library.lookup("R1:2")
        self.assertAlmostEqual(pad.x, 120.0)
        self.assertAlmostEqual(pad.y, 59.2)

    def test_kicad6_reference_and_escaped_quote(self):
        pad = self.library.lookup('U"7:a1')
        self.assertEqual(pad.side, "bottom")
        self.assertAlmostEqual(pad.x, 9.0)
        self.assertAlmostEqual(pad.y, 18.0)

    def test_errors_list_choices(self):
        with self.assertRaisesRegex(PadNotFound, "1, 2"):
            self.library.lookup("R1")
        with self.assertRaisesRegex(PadNotFound, "no footprint"):
            self.library.lookup("C9:1")


if __name__ == "__main__":
    unittest.main()
