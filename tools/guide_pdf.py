"""Render the five guide chapters as linked A4 pages using ReportLab and DejaVu."""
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
pdf.setTitle("Partdown 2 language guide")
pdf.setAuthor("PartUp")
ink, teal = HexColor("#153145"), HexColor("#007469")


def inline(text):
    text = escape(text)
    text = re.sub(r"`([^`]+)`", r'<font name="Code" color="#006466">\1</font>', text)
    text = re.sub(r"\*\*(.+?)\*\*", r'<font name="Bold">\1</font>', text)
    return re.sub(r"\[([^]]+)\]\(([^)]+)\)", lambda m:
                  '<a color="#007469" href="' + ("#" + m[2][:-3] if m[2].endswith(".md") and "/" not in m[2] else m[2])
                  + '">' + m[1] + '</a>', text)


for page, chapter in enumerate(chapters, 1):
    pdf.bookmarkPage(chapter)
    pdf.setFillColor(teal)
    pdf.setFont("Bold", 10)
    pdf.drawString(44, 796, "PARTUP     /     PARTDOWN 2")
    pdf.drawRightString(551, 796, f"LANGUAGE GUIDE     {page:02} / 05")
    pdf.setStrokeColor(teal)
    pdf.line(44, 784, 551, 784)
    pdf.setFont("Body", 9)
    pdf.drawString(44, 32, "github.com/pzfreo/partup")
    pdf.drawRightString(551, 32, "Default features    /    75c507e")
    y = 773
    for block in (root / (chapter + ".md")).read_text().strip().split("\n\n"):
        if block.startswith("[Download"):
            continue
        if block.startswith("```"):
            lines = block.splitlines()[1:-1]
            height = 13 * len(lines) + 17
            pdf.setFillColor(HexColor("#EAF5F3"))
            pdf.roundRect(44, y - height, 507, height, 5, fill=1, stroke=0)
            pdf.setFillColor(ink)
            pdf.setFont("Code", 9.5)
            for i, line in enumerate(lines):
                assert pdf.stringWidth(line, "Code", 9.5) < 483
                pdf.drawString(56, y - 18 - i * 13, line)
            y -= height + 11
            continue
        if block.startswith("#"):
            level, title = block.split(" ", 1)
            if level == "#":
                pdf.addOutlineEntry(title, chapter)
            size = 24 if level == "#" else 14
            y -= size + 7
            pdf.setFont("Bold", size)
            pdf.setFillColor(ink if level == "#" else teal)
            pdf.drawString(44, y, title)
            y -= 11
            continue
        for line in block.splitlines():
            style = ParagraphStyle("body", fontName="Body", fontSize=10.2, leading=14, textColor=ink)
            paragraph = Paragraph(inline(line.replace("- ", "• ", 1) if line.startswith("- ") else line), style)
            y -= paragraph.wrap(507, 800)[1]
            paragraph.drawOn(pdf, 44, y)
            y -= 8
    if y < 44:
        raise ValueError(f"Page {page} overflows at {y}")
    pdf.showPage()
pdf.save()
