"""Regenerate the PartUp lettering subsets from DejaVu 2.37 using fontTools."""
import json
import sys
from pathlib import Path

from fontTools.pens.basePen import BasePen
from fontTools.ttLib import TTFont


class PolygonPen(BasePen):
    def __init__(self, glyphs):
        super().__init__(glyphs)
        self.loops = []

    def _moveTo(self, p):
        self.loops.append([p])

    def _lineTo(self, p):
        if self.loops[-1][-1] != p:
            self.loops[-1].append(p)

    def _qCurveToOne(self, p, b):
        # At the midpoint the displacement from the chord is
        # (2p-a-b)/4. It decreases fourfold at each subdivision.
        a = self.loops[-1][-1]
        n = 1
        while sum((2*p[i]-a[i]-b[i])**2 for i in range(2)) > (8*n*n)**2:
            n *= 2
        for j in range(1, n+1):
            t = j/n
            self._lineTo(tuple((1-t)**2*x + 2*t*(1-t)*y + t*t*z
                               for x, y, z in zip(a, p, b)))

    def _closePath(self):
        loop = self.loops[-1]
        if loop[0] == loop[-1]:
            loop.pop()
        # Reverse TrueType winding for CCW material, CW counters.
        loop.reverse()


def main(argv=None):
    args = sys.argv[1:] if argv is None else argv
    if len(args) != 1:
        raise SystemExit("usage: font_outlines.py <dejavu-ttf-dir>")
    font_dir = Path(args[0])
    out_dir = Path(__file__).resolve().parents[1] / "fonts"
    for key, source in [
        ("bold", "DejaVuSans-Bold"),
        ("sans", "DejaVuSans"),
        ("serif", "DejaVuSerif"),
    ]:
        font = TTFont(font_dir / (source + ".ttf"))
        glyphs = font.getGlyphSet()
        cap = font["glyf"]["H"].yMax
        records = {}
        for code in (*range(32, 127), 0x0106, 0x0143, 0x015A):
            glyph = glyphs[font.getBestCmap()[code]]
            pen = PolygonPen(glyphs)
            glyph.draw(pen)
            records[chr(code)] = [glyph.width, pen.loops]
        out = out_dir / (key + ".json")
        out.write_text(
            json.dumps([cap, records], separators=(",", ":")) + "\n",
            encoding="utf-8",
        )


if __name__ == "__main__":
    main()
