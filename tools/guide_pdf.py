"""Render the guide and reference as linked A4 pages using ReportLab and DejaVu."""
import re
from html import escape
from pathlib import Path

from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen.canvas import Canvas
from reportlab.platypus import Paragraph

root = Path(__file__).resolve().parents[1] / "docs/guide/partdown-2"
chapters = ["index", "sketches", "solids", "files", "export"]
for name, suffix in [("Body", ""), ("Bold", "-Bold"), ("Code", "Mono")]:
    pdfmetrics.registerFont(TTFont(name, f"/usr/share/fonts/truetype/dejavu/DejaVuSans{suffix}.ttf"))

pdf = Canvas(str(root / "partdown-2.pdf"), pagesize=A4, invariant=True)
pdf.setTitle("Partdown 2 language guide and reference")
pdf.setAuthor("PartUp")
ink, teal = HexColor("#153145"), HexColor("#007469")


def target(path):
    if path.startswith("https://"):
        return path
    if path.endswith(".pdf"):
        return "#index"
    dest = ((root / chapter).parent / path.split("#")[0]).resolve().relative_to(root)
    if dest.suffix == ".md":
        return "#" + dest.with_suffix("").as_posix()
    return "https://pzfreo.github.io/partup/partdown-2/" + dest.as_posix()


def inline(text):
    text = escape(text)
    text = re.sub(r"`([^`]+)`", r'<font name="Code" color="#006466">\1</font>', text)
    text = re.sub(r"\*\*(.+?)\*\*", r'<font name="Bold">\1</font>', text)
    return re.sub(r"\[([^]]+)\]\(([^)]+)\)", lambda m:
                  f'<a color="#007469" href="{target(m[2])}">{m[1]}</a>', text)


def header():
    pdf.setFillColor(teal)
    pdf.setFont("Bold", 10)
    pdf.drawString(44, 796, "PARTUP     /     PARTDOWN 2")
    pdf.drawRightString(551, 796, f"LANGUAGE REFERENCE     {pdf.getPageNumber():02}")
    pdf.setStrokeColor(teal)
    pdf.line(44, 784, 551, 784)
    pdf.setFont("Body", 9)
    pdf.drawString(44, 32, "Construct index")
    pdf.linkRect("", "reference/index", (44, 26, 134, 42), thickness=0)
    pdf.drawRightString(551, 32, title)
    return 773


def render(block, y, draw):
    if block.startswith("```"):
        lines = block.splitlines()[1:-1]
        size = min(9.5, 480 / max(pdf.stringWidth(line, "Code", 1) for line in lines))
        assert size >= 7, lines
        height = 13 * len(lines) + 17
        if draw:
            pdf.setFillColor(HexColor("#EAF5F3"))
            pdf.roundRect(44, y - height, 507, height, 5, fill=1, stroke=0)
            pdf.setFillColor(ink)
            pdf.setFont("Code", size)
            for i, line in enumerate(lines):
                pdf.drawString(56, y - 18 - i * 13, line)
        return y - height - 11
    if block.startswith("#"):
        level, heading = block.split(" ", 1)
        size = 22 if level == "#" else 14
        assert pdf.stringWidth(heading, "Bold", size) < 507, heading
        y -= size + 7
        if draw:
            pdf.setFont("Bold", size)
            pdf.setFillColor(ink if level == "#" else teal)
            pdf.drawString(44, y, heading)
        return y - 11
    for line in block.splitlines():
        if line.startswith("| ---"):
            continue
        if line.startswith("|"):
            cells = line.strip("|").split("|")
            widths = [190, 317] if len(cells) == 2 else [100, 180, 227]
        else:
            cells = [line.replace("- ", "• ", 1) if line.startswith("- ") else line]
            widths = [507]
        x, height = 44, 0
        for cell, width in zip(cells, widths, strict=True):
            style = ParagraphStyle("body", fontName="Body", fontSize=10.2, leading=14, textColor=ink)
            paragraph = Paragraph(inline(cell.strip()), style)
            h = paragraph.wrap(width - 4, 800)[1]
            if draw:
                paragraph.drawOn(pdf, x, y-h)
            height = max(height, h)
            x += width
        y -= height + 8
    return y


index = (root / "reference/index.md").read_text()
chapters += ["reference/index"] + ["reference/" + name for name in
    re.findall(r"^\| \[.*?\]\((\w+)\.md\)", index, re.M)]
assert set((root / "reference").glob("*.md")) == {
    root / (c + ".md") for c in chapters if c.startswith("reference/")}
for chapter in chapters:
    content = (root / (chapter + ".md")).read_text().strip()
    title = content.splitlines()[0][2:]
    pdf.bookmarkPage(chapter)
    pdf.addOutlineEntry(title, chapter)
    y = header()
    groups = re.split(r"\n\n(?=## )", content)
    for group in groups:
        blocks = group.split("\n\n")
        trial = y
        for block in blocks:
            trial = render(block, trial, False)
        if trial < 48 and y < 770:
            pdf.showPage()
            y = header()
        for block in blocks:
            if render(block, y, False) < 48:
                pdf.showPage()
                y = header()
            y = render(block, y, True)
            assert y >= 48, chapter
    pdf.showPage()
pdf.save()
