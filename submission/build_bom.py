"""Build the plain-language three-page BOM and system design from the editable CSV."""
import csv
from decimal import Decimal, InvalidOperation
from pathlib import Path
from urllib.parse import urlsplit
from xml.sax.saxutils import escape

from reportlab.lib import colors
from reportlab.lib.pagesizes import landscape, letter
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.enums import TA_RIGHT, TA_CENTER
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Table, TableStyle, PageBreak, Flowable

ROOT = Path(__file__).resolve().parent
INK = colors.HexColor("#163040")
MUTED = colors.HexColor("#506577")
TEAL = colors.HexColor("#125E68")
ACCENT = colors.HexColor("#147D85")
LIGHT = colors.HexColor("#EEF7F7")
LINE = colors.HexColor("#D8E4E9")
AMBER = colors.HexColor("#965B18")
WHITE = colors.white

styles = {
    "title": ParagraphStyle("title", fontName="Helvetica-Bold", fontSize=24, leading=27, textColor=INK, spaceAfter=5),
    "lead": ParagraphStyle("lead", fontName="Helvetica", fontSize=10.5, leading=13, textColor=MUTED, spaceAfter=9),
    "section": ParagraphStyle("section", fontName="Helvetica-Bold", fontSize=12.5, leading=15, textColor=TEAL, spaceBefore=6, spaceAfter=5),
    "body": ParagraphStyle("body", fontName="Helvetica", fontSize=9.5, leading=12.2, textColor=INK, spaceAfter=5),
    "small": ParagraphStyle("small", fontName="Helvetica", fontSize=8.4, leading=10.9, textColor=MUTED, spaceAfter=4),
    "cell": ParagraphStyle("cell", fontName="Helvetica", fontSize=8.5, leading=10.6, textColor=INK),
    "price": ParagraphStyle("price", fontName="Helvetica", fontSize=8.6, leading=10.7, textColor=INK, alignment=TA_RIGHT),
    "head": ParagraphStyle("head", fontName="Helvetica-Bold", fontSize=8.5, leading=10.5, textColor=WHITE),
    "big": ParagraphStyle("big", fontName="Helvetica-Bold", fontSize=17, leading=19, textColor=TEAL, spaceAfter=3),
    "stat": ParagraphStyle("stat", fontName="Helvetica-Bold", fontSize=12, leading=15, textColor=INK),
}

def p(value, style="body", markup=False):
    return Paragraph(str(value) if markup else escape(str(value)), styles[style])

def cash(value):
    try:
        n=Decimal(value)
    except InvalidOperation:
        return value.replace("Included*", "Bundle")
    return f"${n:,.2f}" if n%1 else f"${n:,.0f}"

def link(url,label=None):
    label=label or urlsplit(url).netloc.replace("www.","")
    return f'<a href="{escape(url)}" color="#125E68"><u>{escape(label)}</u></a>'

def source(row):
    return p(link(row["source"]) + "<br/>" + escape(row["basis"]),"cell",True)

def equipment(rows):
    data=[[p(x,"head") for x in ("ID","Make / model","Qty","Unit USD","Total USD","Source / price basis","Notes (role and value)")]]
    for r in rows:
        unit,total=(cash(r[k]) for k in ("unit_usd","extended_usd"))
        data.append([p(r["item"],"cell"),p(r["model"],"cell"),p(r["qty"],"cell"),
                     p(unit,"price"),p(total,"price"),source(r),p(r["notes"],"cell")])
    t=Table(data,colWidths=(27,155,32,62,71,122,263),repeatRows=1,hAlign="LEFT")
    t.setStyle(TableStyle([("BACKGROUND",(0,0),(-1,0),TEAL),
        ("ROWBACKGROUNDS",(0,1),(-1,-1),[WHITE,LIGHT]),("VALIGN",(0,0),(-1,-1),"TOP"),
        ("LEFTPADDING",(0,0),(-1,-1),5),("RIGHTPADDING",(0,0),(-1,-1),5),
        ("TOPPADDING",(0,0),(-1,-1),2.5),("BOTTOMPADDING",(0,0),(-1,-1),2.5),
        ("LINEBELOW",(0,1),(-1,-1),.35,LINE)]))
    return t

def summary_card(total,fixed):
    t=Table([[p("KNOWN PRICED AMOUNT","small"),p("FIXED SCANNER INSTALLATION","small"),p("FULL SYSTEM COST","small")],
             [p(cash(str(total)),"big"),p(cash(str(fixed)),"stat"),p("Not yet known","stat")],
             [p("Includes the estimated wrist mount.","small"),p("15 stations and their power kits.","small"),p("Rover, wrist camera and installation gaps need quotes.","small")]],
             colWidths=(244,244,244))
    t.setStyle(TableStyle([("BACKGROUND",(0,0),(-1,-1),LIGHT),("VALIGN",(0,0),(-1,-1),"TOP"),
       ("TOPPADDING",(0,0),(-1,0),8),("BOTTOMPADDING",(0,-1),(-1,-1),7),
       ("LEFTPADDING",(0,0),(-1,-1),10),("RIGHTPADDING",(0,0),(-1,-1),8),
       ("LINEAFTER",(0,0),(1,-1),.65,LINE)]))
    return t

class Architecture(Flowable):
    """A compact print-safe process diagram. Offline assessment flows one way."""
    def __init__(self):
        super().__init__()
        self.width=732
        self.height=171

    def draw(self):
        c=self.canv
        w,h=224,58
        x=(0,254,508)
        top,bottom=105,12
        def box(px,py,title,lines,offline=False):
            c.setFillColor(colors.HexColor("#FFF8E8") if offline else LIGHT)
            c.setStrokeColor(AMBER if offline else ACCENT)
            c.setLineWidth(.9)
            if offline: c.setDash(4,3)
            c.roundRect(px,py,w,h,7,stroke=1,fill=1)
            c.setDash()
            c.setFillColor(AMBER if offline else TEAL)
            c.setFont("Helvetica-Bold",10.4)
            c.drawString(px+10,py+h-18,title)
            c.setFillColor(INK)
            c.setFont("Helvetica",9)
            for i,line in enumerate(lines):
                c.drawString(px+10,py+h-31-i*11,line)
        def arrow(ax,ay,bx,by):
            c.setStrokeColor(ACCENT);c.setFillColor(ACCENT);c.setLineWidth(1.6)
            c.line(ax,ay,bx,by)
            path=c.beginPath()
            if bx>ax:
                path.moveTo(bx,by);path.lineTo(bx-6,by+3.5);path.lineTo(bx-6,by-3.5)
            elif bx<ax:
                path.moveTo(bx,by);path.lineTo(bx+6,by+3.5);path.lineTo(bx+6,by-3.5)
            else:
                path.moveTo(bx,by);path.lineTo(bx-3.5,by+6);path.lineTo(bx+3.5,by+6)
            path.close();c.drawPath(path,fill=1,stroke=0)

        box(x[0],top,"1  Fixed scanning",["15 Leica P40 scanners","Two passes and targeted follow-ups"])
        box(x[1],top,"2  Find missing detail",["Initial measured cloud and gaps","Uncertainty guides the next views"])
        box(x[2],top,"3  Rover close-up scanning",["RB-KAIROS+ / UR12e / MR130","Two S300 scanners guide movement"])
        box(x[2],bottom,"4  Estimate position and align",["Scanner returns, wheel motion and","arm encoders; reject poor matches"])
        box(x[1],bottom,"5  Combine accepted scans",["Join registered measured points","One complete binary PLY file"])
        box(x[0],bottom,"6  Independent accuracy check",["Offline reference comparison only","No feedback to the scanning system"],True)
        arrow(x[0]+w+4,top+h/2,x[1]-5,top+h/2)
        arrow(x[1]+w+4,top+h/2,x[2]-5,top+h/2)
        arrow(x[2]+w/2,top-5,x[2]+w/2,bottom+h+5)
        arrow(x[2]-5,bottom+h/2,x[1]+w+5,bottom+h/2)
        arrow(x[1]-5,bottom+h/2,x[0]+w+5,bottom+h/2)

def footer(c,doc):
    width,_=landscape(letter)
    c.setStrokeColor(LINE);c.line(30,28,width-30,28)
    c.setFillColor(MUTED);c.setFont("Helvetica",8)
    c.drawString(30,16,"Gray Matter | Hangar Scan Challenge | 18 Dec 2026 | Simulated design; procurement gaps disclosed")
    c.drawRightString(width-30,16,f"{doc.page} / 3")

def main():
    with (ROOT/"bom.csv").open(newline="",encoding="utf-8-sig") as handle:
        rows=list(csv.DictReader(handle))
    fixed=[r for r in rows if r["item"].startswith("F")]
    mobile=[r for r in rows if r["item"].startswith("M")]
    proposed=[r for r in rows if r["item"] in {"G1","G2","G3"}]
    gaps=[r for r in rows if r["item"] in {"G4","G5","G6"}]
    fixed_total=sum(Decimal(r["extended_usd"]) for r in fixed)
    mount=Decimal(next(r["extended_usd"] for r in mobile if r["item"]=="M8"))
    base=Decimal(next(r["extended_usd"] for r in mobile if r["item"]=="M1"))
    arm=Decimal(next(r["extended_usd"] for r in mobile if r["item"]=="M2"))
    total=fixed_total+mount+base+arm
    assert fixed_total==Decimal("530070") and total==Decimal("621987")

    story=[p("Hardware bill of materials","title"),
        p("Fixed scanning equipment | 15 stations around the hangar | USD estimates","lead"),
        p("Sourced planning subtotal "+cash(str(total))+" USD","big"),p("Fixed equipment $530,070 + mount $470 + rover base estimate $53,994 + arm estimate $37,453. Full installed cost is unknown.","small"),Spacer(1,4),
        equipment(fixed),
        p("Price notes","section"),
        p("Scanner/support subtotal $494,970; external power $35,100. Price evidence recorded 17-18 Dec 2026. Scanner prices use a used-kit listing inclusive of VAT. Power prices use a 2018 Washington contract benchmark; current quotes are needed. Exchange rate USD 1.175/EUR, 31 Dec 2025. Prices are mixed-tax estimates; freight and extra taxes are excluded.","small"),
        p(link("https://www.ecb.europa.eu/stats/exchange/eurofxref/shared/pdf/2025/12/20251231.pdf#page=1","FX reference")+" &nbsp;|&nbsp; "+link("https://leica-geosystems.com/en-us/contact-us/sales_support","Leica quote route")+" &nbsp;|&nbsp; "+link("https://www.allenprecision.com/shop/1-098252-766783-ext-universal-battery-467?category=709","External battery source")+" &nbsp;|&nbsp; "+link("https://survey.crkennedy.com.au/products/lg766784/leica-gkl271-charging-station-for-geb271","Battery station source"),"small",True),
        PageBreak(),
        p("Mobile scanning and open costs","title"),
        p("Separate base and arm estimates. Integrated quote and camera price pending.","lead"),
        equipment([r for r in mobile if r["item"] in {"M1","M2","M4","M7","M8"}]),p("Requested bundle and inactive references","section"),equipment([r for r in mobile if r["item"] in {"M3","M5","M6"}]),
        p("Sensor count: 18 active modeled measurement products (15 P40s, two S300s, one MR130) and 2 reserved inactive references (D435, VN-100); 20 total. RFQ means supplier quote required. Bundle items are counted in the base estimate once. Base and arm are separate planning benchmarks; replace both with the integrated quote. CHF/USD conversion uses ECB USD 1.175 and CHF 0.9314 per EUR (31 Dec 2025).","small"),
        p("Possible additional cables - excluded from the subtotal","section"),
        p(" | ".join(escape(r["model"].replace(" (conditional)",""))+" - "+cash(r["unit_usd"])+" each (1); "+link(r["source"],"Source") for r in proposed),"small",True),p("Excluded until cable fit and bundle contents are confirmed.","small"),
        p("Required integration items - exact installed cost unresolved","section")]
    for r in gaps:
        story.append(p("<b>"+escape(r["item"])+"</b> "+escape(r["notes"])+" "+link(r["source"],"Manufacturer support"),"small",True))
    story += [p("No added gantry, crane modification, optional 3D lidar, AI vision, tracker or gripper. Full installed cost remains unknown.","small"),
        PageBreak(),p("System design and results","title"),
        p("The scanners and mobile robot work together to build a measured 3D view of a stationary object.","lead"),
        Architecture(), 
        p("How it works","section"),
        p("Fixed scanner positions are estimated from measured hangar surfaces. Fixed scanners cover the object and revisit gaps. The rover uses its navigation scans and wheel measurements to approach gaps, folds its arm for travel and stops before capturing close-up scans. Accepted overlapping scans are aligned and saved in one PLY; rejected scans and unexpected contacts are logged. Planning and registration use measured data and estimated positions only. The object reference and simulator-known positions remain outside processing. The object stays stationary with no planned contact."),
        p("Power and realistic limits","section"),
        p("Each fixed external battery is modeled with 188.97 Wh usable, 60 W nominal and 95 W stress draw; typical external recharge is 3.5 hours. No charging cycle is simulated and internal batteries receive no acquisition credit. Loaded rover runtime and charging, camera 24 V / 5 A supply, cable fit, station retention and safety validation remain open. Physical equipment is uncommissioned."),
        p("Independently measured results","section")]
    stats=Table([[p("Scan","head"),p("Within 3 mm","head"),p("Within 100 mm","head"),p("Measured points / status","head")],
                 [p("Best combined (R15)","cell"),p("97.2242%","stat"),p("99.9094%","cell"),p("1,796,233,454 | completed aggregate PLY, 21.55 GB","cell")],
                 [p("Earlier continuous (R11)","cell"),p("97.1299%","cell"),p("99.9073%","cell"),p("1,704,276,097 | stopped before autonomous completion","cell")]],
                 colWidths=(165,105,105,357),hAlign="LEFT")
    stats.setStyle(TableStyle([("BACKGROUND",(0,0),(-1,0),TEAL),("BACKGROUND",(0,1),(-1,1),LIGHT),
        ("VALIGN",(0,0),(-1,-1),"MIDDLE"),("TOPPADDING",(0,0),(-1,-1),5),
        ("BOTTOMPADDING",(0,0),(-1,-1),5),("LINEBELOW",(0,2),(-1,2),.5,LINE)]))
    story.extend([stats,Spacer(1,5),
        p("Scores use one million matched reference surface samples. The best result combines separately calibrated runs; the final continuation attempted five captures, accepted none and logged zero motion events. A fully completed single autonomous upload, battery/charging realism, complete local and hosted execution, and all-hardware pricing remain open. The 99.7% project target is outstanding.","small"),
        p(link("https://amogh0109.github.io/gray-matter-hangar-scan/best/","Explore the measured scan")+" &nbsp;|&nbsp; "+link("https://amogh0109.github.io/gray-matter-hangar-scan/best/independent-assessment.json","Independent result")+" &nbsp;|&nbsp; "+link("https://amogh0109.github.io/gray-matter-hangar-scan/best/earlier-scan-assessment.json","Earlier run result")+" &nbsp;|&nbsp; "+link("https://github.com/amogh0109/gray-matter-hangar-scan/blob/main/submission/sensor-config-DRAFT.json","Sensor settings and datasheets"),"small",True)])
    doc=SimpleDocTemplate(str(ROOT/"Gray-Matter-BOM.pdf"),pagesize=landscape(letter),leftMargin=30,rightMargin=30,topMargin=20,bottomMargin=36,title="Gray Matter - Hardware BOM and system design",author="Amogh Wyawahare")
    doc.build(story,onFirstPage=footer,onLaterPages=footer)
    print("Built",ROOT/"Gray-Matter-BOM.pdf", "planning subtotal",total)

if __name__=="__main__":main()