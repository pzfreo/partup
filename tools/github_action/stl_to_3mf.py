"""Pure-stdlib STL-to-3MF fallback converter.

Used automatically when an installed ``partup`` binary predates native
``partup build --3mf`` support. Produces a valid 3MF Core Specification 1.2.3
millimetre archive with deduplicated vertices, triangle mesh, optional
``<basematerials>`` color, and PartUp metadata.
"""

from __future__ import annotations

import html
import math
import struct
import zipfile
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple


def xml_escape(text: str) -> str:
    """Escape XML text/attributes including quotes and strip invalid XML 1.0 control chars."""
    cleaned = "".join(
        ch for ch in str(text) if ord(ch) >= 0x20 or ch in ("\t", "\n", "\r")
    )
    return html.escape(cleaned, quote=True)

CONTENT_TYPES_XML = """<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>
"""

RELS_XML = """<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>
"""

NAMED_COLORS: Dict[str, str] = {
    "red": "#D64541",
    "green": "#44A860",
    "blue": "#4287D6",
    "yellow": "#ECCC44",
    "orange": "#EA8C38",
    "amber": "#E69F48",
    "purple": "#946CCE",
    "violet": "#946CCE",
    "cyan": "#40BAD4",
    "teal": "#389E94",
    "sage": "#7CA88A",
    "magenta": "#C64EA2",
    "pink": "#E284A8",
    "coral": "#D8685C",
    "white": "#F2F4F6",
    "black": "#22262C",
    "gray": "#8A9098",
    "grey": "#8A9098",
    "slate": "#667C94",
    "silver": "#BAC2CA",
    "aluminum": "#BAC2CA",
    "aluminium": "#BAC2CA",
    "steel": "#8E9AA6",
    "titanium": "#848A92",
    "gold": "#DAB444",
    "brass": "#CAA64E",
    "bronze": "#AE7A44",
    "copper": "#C4724E",
    "brown": "#8A5C3E",
    "sand": "#D0B880",
    "navy": "#2C4A80",
    "indigo": "#525CB8",
}


def normalize_srgb_hex(color: Optional[str]) -> Optional[str]:
    """Normalize a Partdown color name or #RGB/#RRGGBB string to ``#RRGGBB``."""
    if not color:
        return None
    s = color.strip()
    if not s:
        return None
    if s.startswith("#"):
        h = s[1:]
        if len(h) == 6 and all(c in "0123456789abcdefABCDEF" for c in h):
            return "#" + h.upper()
        if len(h) == 3 and all(c in "0123456789abcdefABCDEF" for c in h):
            return "#" + "".join(c * 2 for c in h).upper()
        return None
    return NAMED_COLORS.get(s.lower())


def _is_binary_stl(data: bytes) -> bool:
    if len(data) < 84:
        return False
    tri_count = struct.unpack_from("<I", data, 80)[0]
    expected = 84 + tri_count * 50
    return expected == len(data)


def parse_stl_triangles(data: bytes) -> List[Tuple[Tuple[float, float, float], ...]]:
    """Parse binary or ASCII STL bytes into a list of 3-vertex triangles."""
    if _is_binary_stl(data):
        tri_count = struct.unpack_from("<I", data, 80)[0]
        tris: List[Tuple[Tuple[float, float, float], ...]] = []
        offset = 84
        for _ in range(tri_count):
            # 3 normal floats + 9 vertex floats + 2-byte attribute count
            vals = struct.unpack_from("<12fH", data, offset)
            offset += 50
            v0 = (vals[3], vals[4], vals[5])
            v1 = (vals[6], vals[7], vals[8])
            v2 = (vals[9], vals[10], vals[11])
            tris.append((v0, v1, v2))
        return tris

    # ASCII STL fallback
    text = data.decode("utf-8", errors="replace")
    tris = []
    cur: List[Tuple[float, float, float]] = []
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if line.lower().startswith("vertex "):
            parts = line.split()
            if len(parts) >= 4:
                try:
                    pt = (float(parts[1]), float(parts[2]), float(parts[3]))
                except ValueError:
                    continue
                cur.append(pt)
                if len(cur) == 3:
                    tris.append((cur[0], cur[1], cur[2]))
                    cur = []
    return tris


def _deduplicate_mesh(
    triangles: Sequence[Tuple[Tuple[float, float, float], ...]],
) -> Tuple[List[Tuple[float, float, float]], List[Tuple[int, int, int]]]:
    vertex_map: Dict[Tuple[float, float, float], int] = {}
    vertices: List[Tuple[float, float, float]] = []
    indices: List[Tuple[int, int, int]] = []

    def intern(v: Tuple[float, float, float]) -> int:
        # Quantize to 1e-6 mm (~1 nm) for clean vertex welding without distortion
        key = (
            round(0.0 if v[0] == 0.0 else v[0], 6),
            round(0.0 if v[1] == 0.0 else v[1], 6),
            round(0.0 if v[2] == 0.0 else v[2], 6),
        )
        idx = vertex_map.get(key)
        if idx is None:
            idx = len(vertices)
            vertex_map[key] = idx
            vertices.append(key)
        return idx

    for v0, v1, v2 in triangles:
        if not all(math.isfinite(c) for p in (v0, v1, v2) for c in p):
            continue
        i0 = intern(v0)
        i1 = intern(v1)
        i2 = intern(v2)
        if i0 != i1 and i1 != i2 and i2 != i0:
            indices.append((i0, i1, i2))

    return vertices, indices


def _fmt_coord(val: float) -> str:
    if val == 0.0:
        return "0"
    s = f"{val:.6f}".rstrip("0").rstrip(".")
    return "0" if s == "-0" else s


def stl_to_3mf(
    stl_path: Path,
    out_3mf_path: Path,
    *,
    name: Optional[str] = None,
    color: Optional[str] = None,
    material: Optional[str] = None,
    application: str = "PartUp GitHub Action",
) -> Tuple[int, int]:
    """Convert an STL file into a valid millimetre 3MF archive.

    Returns ``(vertex_count, triangle_count)``.
    """
    raw = stl_path.read_bytes()
    tris = parse_stl_triangles(raw)
    vertices, indices = _deduplicate_mesh(tris)
    if not indices:
        raise ValueError(f"STL file '{stl_path}' contains no valid triangles")

    part_title = name or stl_path.stem
    srgb = normalize_srgb_hex(color)

    lines: List[str] = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">',
        f'  <metadata name="Title">{xml_escape(part_title)}</metadata>',
        f'  <metadata name="Application">{xml_escape(application)}</metadata>',
    ]
    if material:
        lines.append(f'  <metadata name="Description">{xml_escape(material)}</metadata>')

    lines.append("  <resources>")
    obj_attrs = f'id="2" type="model" name="{xml_escape(part_title)}"'
    if srgb:
        mat_name = xml_escape(material or part_title)
        lines.append('    <basematerials id="1">')
        lines.append(f'      <base name="{mat_name}" displaycolor="{srgb}"/>')
        lines.append("    </basematerials>")
        obj_attrs += ' pid="1" pindex="0"'

    lines.append(f"    <object {obj_attrs}>")
    lines.append("      <mesh>")
    lines.append("        <vertices>")
    for x, y, z in vertices:
        lines.append(
            f'          <vertex x="{_fmt_coord(x)}" y="{_fmt_coord(y)}" z="{_fmt_coord(z)}"/>'
        )
    lines.append("        </vertices>")
    lines.append("        <triangles>")
    for i0, i1, i2 in indices:
        lines.append(f'          <triangle v1="{i0}" v2="{i1}" v3="{i2}"/>')
    lines.append("        </triangles>")
    lines.append("      </mesh>")
    lines.append("    </object>")
    lines.append("  </resources>")
    lines.append("  <build>")
    lines.append('    <item objectid="2"/>')
    lines.append("  </build>")
    lines.append("</model>")
    model_xml = "\n".join(lines) + "\n"

    out_3mf_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = out_3mf_path.with_suffix(out_3mf_path.suffix + ".tmp")
    with zipfile.ZipFile(tmp_path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        zf.writestr("[Content_Types].xml", CONTENT_TYPES_XML)
        zf.writestr("_rels/.rels", RELS_XML)
        zf.writestr("3D/3dmodel.model", model_xml)
    tmp_path.replace(out_3mf_path)
    return len(vertices), len(indices)
