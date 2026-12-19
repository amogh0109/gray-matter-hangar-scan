"""Build the draft reviewer-format BOM, followed by its system write-up."""

import argparse
import csv
from decimal import Decimal, InvalidOperation
from pathlib import Path
from urllib.parse import urlsplit
from xml.sax.saxutils import escape

from reportlab.lib import colors
from reportlab.lib.enums import TA_RIGHT
from reportlab.lib.pagesizes import landscape, letter
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.platypus import PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle


ROOT = Path(__file__).resolve().parent
OUT = ROOT / "Gray-Matter-BOM-DRAFT.pdf"
INK = colors.HexColor("#182D3C")
TEAL = colors.HexColor("#176B75")
MUTED = colors.HexColor("#536874")
LIGHT = colors.HexColor("#EEF3F4")


styles = getSampleStyleSheet()
styles.add(ParagraphStyle(name="Cell", fontName="Helvetica", fontSize=8.5, leading=11, textColor=INK, spaceAfter=0))
styles.add(ParagraphStyle(name="CellRight", parent=styles["Cell"], alignment=TA_RIGHT))
styles.add(ParagraphStyle(name="ColHead", parent=styles["Cell"], fontName="Helvetica-Bold", textColor=colors.white))
styles.add(ParagraphStyle(name="TitleCustom", fontName="Helvetica-Bold", fontSize=24, leading=28, textColor=INK, spaceAfter=8))
styles.add(ParagraphStyle(name="SectionCustom", fontName="Helvetica-Bold", fontSize=15, leading=18, textColor=TEAL, spaceBefore=8, spaceAfter=7))
styles.add(ParagraphStyle(name="BodyCustom", fontName="Helvetica", fontSize=10, leading=13, textColor=INK, spaceAfter=7))
styles.add(ParagraphStyle(name="Lead", parent=styles["BodyCustom"], fontSize=11, textColor=MUTED))


def para(value, style="Cell"):
    return Paragraph(escape(str(value)), styles[style])


def price(value):
    try:
        number = Decimal(value)
    except InvalidOperation:
        return value
    return f"${number:,.2f}" if number % 1 else f"${number:,.0f}"


def source_link(url):
    domain = urlsplit(url).netloc.replace("www.", "")
    return Paragraph(f'<link href="{escape(url)}" color="#176B75"><u>{escape(domain)}</u></link>', styles["Cell"])


def table(rows):
    headings = ["Item", "Make / model", "Qty", "Unit USD", "Extended USD", "Basis", "Source", "Notes / cost-benefit justification"]
    data = [[para(value, "ColHead") for value in headings]]
    for row in rows:
        data.append([
            para(row["item"]), para(row["model"]), para(row["qty"]),
            para(price(row["unit_usd"]), "CellRight"), para(price(row["extended_usd"]), "CellRight"),
            para(row["basis"]), source_link(row["source"]), para(row["notes"]),
        ])
    result = Table(data, colWidths=(32, 120, 30, 63, 71, 104, 105, 211), repeatRows=1, hAlign="LEFT")
    result.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, 0), TEAL),
        ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, LIGHT]),
        ("VALIGN", (0, 0), (-1, -1), "TOP"),
        ("LEFTPADDING", (0, 0), (-1, -1), 5), ("RIGHTPADDING", (0, 0), (-1, -1), 5),
        ("TOPPADDING", (0, 0), (-1, -1), 6), ("BOTTOMPADDING", (0, 0), (-1, -1), 6),
        ("LINEBELOW", (0, 0), (-1, 0), 0.6, TEAL),
        ("LINEBELOW", (0, 1), (-1, -1), 0.3, colors.HexColor("#D6E0E1")),
    ]))
    return result


def footer(canvas, doc):
    canvas.saveState()
    width, _ = landscape(letter)
    canvas.setStrokeColor(TEAL)
    canvas.line(28, 28, width - 28, 28)
    canvas.setFillColor(MUTED)
    canvas.setFont("Helvetica", 8)
    canvas.drawString(28, 15, f"Gray Matter | Powered S04 candidate | 18 Dec 2026 | {doc.release_label}")
    canvas.drawRightString(width - 28, 15, f"Page {doc.page}")
    canvas.restoreState()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--submission-candidate", action="store_true", help="Produce the separately named frozen candidate with disclosed gaps")
    args = parser.parse_args()
    output = ROOT / "Gray-Matter-BOM.pdf" if args.submission_candidate else OUT
    with (ROOT / "bom.csv").open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert all(None not in row and all(value is not None for value in row.values()) for row in rows)
    fixed = [row for row in rows if row["item"].startswith("F")]
    moving = [row for row in rows if row["item"].startswith("M")]
    gaps = [row for row in rows if row["item"].startswith("G")]
    fixed_total = sum(Decimal(row["extended_usd"]) for row in fixed)
    known = fixed_total + Decimal(next(row["extended_usd"] for row in moving if row["item"] == "M8"))
    assert fixed_total == Decimal(530070)

    story = [para("Bill of materials", "TitleCustom"),
             para("Hangar Scan Challenge | 15 P40 stations + RB-KAIROS+ / UR12e + MR130", "Lead"),
             para(f"Quantified candidate line subtotal: {price(str(known))} USD. Installed total: unknown (RFQs and integration gaps). Figures are sourced estimates, including historical conversion and contract benchmarks, rather than confirmed delivered quotations. Mixed tax bases; freight and additional taxes excluded.", "BodyCustom"),
             para("Fixed installation and kit inclusions", "SectionCustom"), table(fixed[:7]),
             para("Fixed scanner and support subtotal: $494,970 USD. Existing hangar and crane are supplied environment geometry. No added gantry or crane modification is selected.", "BodyCustom"),
             PageBreak(), para("Station power and pricing basis", "TitleCustom"),
             para("External power kits, one per fixed station", "SectionCustom"), table(fixed[7:]),
             para(f"External kit subtotal: $35,100. Combined fixed subtotal: {price(str(fixed_total))}. Price basis is a 2018 contract benchmark; current RFQ and delivered variants are open.", "BodyCustom"),
             para("Pricing evidence and assumptions", "SectionCustom"),
             para("Research access dates: 17-18 Dec 2026, as recorded in the project hardware research. The P40 used listing is EUR 27,360 including VAT; the historical ECB 31 Dec 2025 rate of 1.175 USD/EUR yields $32,148. The same illustrative conversion applies to Zivid store accessories. External power unit prices use the 2018 WA contract benchmark; current procurement routes are catalogued in the power qualification. No estimated installed total is asserted while essential price lines remain unresolved.", "BodyCustom"),
             Paragraph('<link href="https://www.ecb.europa.eu/stats/exchange/eurofxref/shared/pdf/2025/12/20251231.pdf#page=1" color="#176B75"><u>FX reference</u></link> | <link href="https://leica-geosystems.com/en-us/contact-us/sales_support" color="#176B75"><u>Leica RFQ</u></link> | <link href="https://www.allenprecision.com/shop/1-098252-766783-ext-universal-battery-467?category=709" color="#176B75"><u>GEB271 procurement</u></link> | <link href="https://survey.crkennedy.com.au/products/lg766784/leica-gkl271-charging-station-for-geb271" color="#176B75"><u>GKL271 procurement</u></link>', styles["BodyCustom"]),
             PageBreak(), para("Mobile platform and wrist", "TitleCustom"), table(moving),
             para("* Requested factory package inclusion. Confirm actual quote and do not double-charge bundled components. The $470 mount estimate remains subject to bundle confirmation.", "BodyCustom"),
             PageBreak(), para("Unresolved integration and price items", "TitleCustom"),
             para("These candidate accessories and gaps are excluded from the quantified subtotal. Their selection, fit, quantities, prices and bundle inclusion require reconciliation before delivery.", "BodyCustom"), table(gaps),
             PageBreak()]

    for paragraph in (ROOT / "system-writeup.md").read_text(encoding="utf-8").split("\n\n"):
        value = paragraph.strip().replace("\n", " ")
        if value.startswith("# "):
            story.append(para(value[2:], "TitleCustom"))
        elif value.startswith("## "):
            story.append(para(value[3:], "SectionCustom"))
        elif value:
            story.append(para(value, "BodyCustom"))

    label = "SUBMISSION CANDIDATE - disclosed gaps" if args.submission_candidate else "DRAFT - outstanding price and technical gaps"
    doc = SimpleDocTemplate(str(output), pagesize=landscape(letter), leftMargin=22, rightMargin=22,
                            topMargin=26, bottomMargin=41, title=f"Gray Matter BOM - {label}", author="Amogh Wyawahare")
    doc.release_label = label
    doc.build(story, onFirstPage=footer, onLaterPages=footer)
    print(f"Saved {output} ({output.stat().st_size:,} bytes); candidate known-price subtotal {price(str(known))}")


if __name__ == "__main__":
    main()
