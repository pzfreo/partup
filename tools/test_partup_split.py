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

    def test_needs_split_detector(self):
        # Untrimmed torus with two seams does not need splitting.
        untrimmed_torus = (
            b"#10=TOROIDAL_SURFACE('',#1,5.,2.);\n"
            b"#20=PCURVE('',#10,#21);\n"
            b"#22=PCURVE('',#10,#23);\n"
            b"#30=SEAM_CURVE('',#31,(#20,#22));\n"
            b"#32=SEAM_CURVE('',#33,(#20,#22));\n"
        )
        self.assertFalse(needs_split(untrimmed_torus))
        # Adding a shared surface curve triggers splitting on a two-seam torus.
        trimmed_torus = untrimmed_torus + (
            b"#40=PLANE('',#2);\n"
            b"#41=PCURVE('',#40,#42);\n"
            b"#43=SURFACE_CURVE('',#44,(#20,#41));\n"
        )
        self.assertTrue(needs_split(trimmed_torus))
        # A trimmed surface of revolution needs only one seam.
        trimmed_rev = (
            b"#10=SURFACE_OF_REVOLUTION('',#1,#2);\n"
            b"#20=PCURVE('',#10,#21);\n"
            b"#22=PCURVE('',#10,#23);\n"
            b"#30=SEAM_CURVE('',#31,(#20,#22));\n"
            b"#40=PLANE('',#3);\n"
            b"#41=PCURVE('',#40,#42);\n"
            b"#43=SURFACE_CURVE('',#44,(#20,#41));\n"
        )
        self.assertTrue(needs_split(trimmed_rev))
        # A single-seam torus is already split along one periodic parameter.
        one_seam_torus = trimmed_torus.replace(b"#32=SEAM_CURVE('',#33,(#20,#22));\n", b"")
        self.assertFalse(needs_split(one_seam_torus))


if __name__ == "__main__":
    unittest.main()
