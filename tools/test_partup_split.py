"""Original solids for the optional closed-face export profile."""

import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from partup_split import needs_split

EXPORTER = Path(__file__).with_name("partup_split.py")
COMPILER = os.environ.get("PARTUP") or os.environ.get("UPPART", "partup")
RING = """
sketch s on xz { p=circle(r:2,center:[5,0]) }
ring=revolve(s,axis:y)
"""
SPINDLE = """
sketch s on xz { p=path([0,-6],arc([0,6],through:[3,0])) }
spindle=revolve(s,axis:y)
sketch clip on xy(7) { p=rect(10,10) }
slot=cut(clip,depth:2)
"""
SLOT = """
sketch clip on xy(3) { p=rect(6,16,center:[-6,0]) }
slot=cut(clip,depth:6)
"""


class Export(unittest.TestCase):
    def compare(self, body, split):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            part = path / "fixture.part"
            part.write_text('partdown 2 part "Trim" {' + body + '}')
            src = path / "src.step"
            dst = path / "dst.step"
            subprocess.run([COMPILER, "build", part, "-o", src], check=True)
            command = [sys.executable, EXPORTER, "build", part, "-o", dst]
            subprocess.run(command, check=True)
            before, after = src.read_bytes(), dst.read_bytes()
            # The native writer can already partition both trimmed controls.
            # In that case the optional wrapper must preserve every byte.
            surface = (
                b"TOROIDAL_SURFACE(" if body.startswith(RING) else b"SURFACE_OF_REVOLUTION("
            )
            if split and before.count(surface) > 1:
                self.assertEqual(before.count(surface), 2)
                self.assertIn(b"LENGTH_MEASURE(1.E-7)", before)
                self.assertNotIn(b"SEAM_CURVE(", before)
                self.assertFalse(needs_split(before))
                self.assertEqual(before, after)
                return
            self.assertEqual(needs_split(before), split)
            if split:
                self.assertGreater(after.count(b"ADVANCED_FACE("), before.count(b"ADVANCED_FACE("))
                self.assertIn(b"LENGTH_MEASURE(1.E-07)", after)
                self.assertIn(b"AUTOMOTIVE_DESIGN", after)
            else:
                self.assertEqual(before, after)
                self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)
                self.assertEqual(dst.read_bytes(), after)

    def test_trimmed_torus(self):
        self.compare(RING + SLOT, True)

    def test_pole(self):
        self.compare(SPINDLE, True)

    def test_whole_torus(self):
        self.compare(RING, False)


if __name__ == "__main__":
    unittest.main()
