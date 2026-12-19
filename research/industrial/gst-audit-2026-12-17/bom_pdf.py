"""Build the two-page GST research PDF using the bundled ReportLab and pypdf."""
from pathlib import Path
from reportlab.pdfgen import canvas
from reportlab.lib.colors import HexColor as col
from reportlab.lib.utils import simpleSplit
from pypdf import PdfReader
import json
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
p=ROOT/'output/pdf/gray-matter-gst-bom-2026-12-17.pdf'
p.parent.mkdir(parents=True,exist_ok=True)
j=json.loads((HERE/'cost-ledger.json').read_text())
c=canvas.Canvas(str(p),pagesize=(910,730))
c.setTitle('Gray Matter | P40 GST engineering bill of materials')
c.setAuthor('Gray Matter project')
navy='#132b42'
teal='#00645e'
ink='#132b42'
gray='#465867'
muted='#e5eeef'
yellow='#a04d15'

def box(x,y,w,h,fill):
    c.setFillColor(col(fill))
    c.rect(x,y,w,h,stroke=0,fill=1)
def t(x,y,s,size=10,color=ink,b=False,right=False):
    c.setFont('Helvetica-Bold' if b else 'Helvetica',size)
    c.setFillColor(col(color))
    (c.drawRightString if right else c.drawString)(x,y,s)
def wrap(x,y,w,s,size=10,leading=12,color=ink,b=False):
    font='Helvetica-Bold' if b else 'Helvetica'
    for line in simpleSplit(s,font,size,w):
        t(x,y,line,size,color,b)
        y-=leading
    return y
def link(x,y,s,url):
    w=c.stringWidth(s,'Helvetica-Bold',9.4)
    t(x,y,s,9.4,teal,True)
    c.setStrokeColor(col(teal))
    c.line(x,y-2,x+w,y-2)
    c.linkURL(url,(x,y-4,x+w,y+10),relative=0,thickness=0)
def mainpage(n,title,subtitle):
    box(0,716,910,14,teal)
    t(30,686,'GRAY MATTER    /    16-STATION INDUSTRIAL SCANNING TRIAL',10,teal,True)
    t(880,686,'17 DEC 2026     /     ENGINEERING ESTIMATE',10,yellow,True,True)
    t(30,651,title,26,navy,True)
    t(30,630,subtitle,11,gray)
    box(30,38,850,1,muted)
    t(30,20,'P40 GST   /   Equipment and methods     -     USD estimates exclude installation and site-specific costs.',9,gray)
    t(880,20,str(n)+'   /   2',10,teal,True,True)
def cash(a):
    return format(a,',.2f') if a else 'Included'
mainpage(1,'Hardware bill of materials','Sixteen upright Leica ScanStation P40s and one Robotnik RB-KAIROS. Click a source to inspect the price basis.')
x=[30,95,265,302,380,468,589,880]
box(30,590,850,24,navy)
for i,key in enumerate(['Item','Make and model','Qty','Unit USD','Extended USD','Basis and source','Notes']):
    t(x[i]+5,598,key,9.5,'#ffffff',True)
y=590
for n,r in enumerate(j['lines']):
    h=35 if n not in (0,6) else 43
    box(30,y-h,850,h,'#f0f5f6' if n%2==0 else '#ffffff')
    if n==6:box(30,y-1,850,1,teal)
    t(35,y-13,r['group'],9.3,teal,True)
    assert wrap(100,y-13,158,r['model'],9.6,11,ink,True)>=y-h-2
    t(286,y-13,str(r['quantity']),9.5,ink,False,True)
    for xpos,num in [(375,r['unit_usd']),(463,r['extended_usd'])]:
        t(xpos,y-13,cash(num),9.5,ink,False,True)
    link(473,y-13,r['basis'],r['source_url'])
    end=wrap(594,y-12,280,r['notes'],9.15,10)
    assert end>=y-h-7,(r['model'],end,y-h)
    y-=h
box(30,y-34,850,34,navy)
for xpos,k,num in [(42,'FIXED',j['fixed_usd']),(295,'MOBILE',j['mobile_usd']),(570,'EQUIPMENT ESTIMATE',j['scenario_total_usd'])]:
    t(xpos,y-21,k,9.8,'#b9e8df',True)
    t(xpos+125,y-22,'$'+cash(num),13,'#ffffff',True)
y=wrap(30,y-52,850,'This scenario treats the used scanner price as a bare head. If tribrachs, batteries and chargers are already included, remove those three lines. With separate tripods and spreaders the total then falls to $574,666.25. Confirm kit contents and simultaneous availability of 16 calibrated heads.',10.2,13,gray)
link(30,y-3,'ECB exchange-rate reference, 31 Dec 2025',j['fx'])
t(246,y-3,'The rover starting price is a proxy. Freight, tax, licenses, commissioning, hosting and site work are excluded.',9.6,gray)
c.showPage()
mainpage(2,'System write-up','Scope covers a fresh, autonomous P40 GST simulation. This document does not certify physical installation or report a coverage result.')
def section(x,y,w,title,body):
    box(x,y-3,4,17,teal)
    t(x+13,y,title,14,navy,True)
    yy=wrap(x,y-23,w,body,11.2,15,gray)
    assert yy>y-153,(title,yy,y)
    return yy
section(30,586,405,'01   Architecture and placement',
'An uploaded STL enters the physics scene only. MuJoCo compiles the known hangar and instrument assemblies. NVIDIA Warp traces full-resolution scanner rays on the compiled meshes. Eight stations sit on the floor and eight on the 12 m catwalk, with optical centers 1.65 m above each deck. S10 remains retired. The rover carries one stereo camera, two navigation scanners and an IMU. This counts 20 products conservatively.')
section(474,586,405,'02   Acquisition and time',
'Each P40 takes one full-dome Speed, 120 m Normal scan at 0.8 mm per 10 m. The 80,555 columns are documented. The 32,446 rows and seam phase are inferred. Parallel scan time is estimated at 54 min 06 s before calibration, transfer, replanning or travel. Two GEB242 packs give 171.68 Wh nominal per scanner. No pack swap or automatic recharge is assumed. Rover charge time is still unverified.')
section(30,411,405,'03   Pose estimation and registration',
'Fit noisy measured rays to known hangar walls and floor. Reject an underconstrained registration and transform accepted returns with estimated poses. A coarse keyed orientation is assumed. Building returns and measured fixture envelopes are filtered. No active targets or prior object map are used. The planner receives the measured fixed cloud and observed space. Wheel odometry and a launch laser alignment seed the rover estimate.')
section(474,411,405,'04   Autonomous search and stitching',
'Mobile exploration selects weak or missing views, updates local free space and replans when observations disagree. It captures full 1280 by 720 depth frames at settled poses. The registration stage fits mobile overlap to measured returns using planar pose corrections, keeping odometry where fits are not accepted. The output combines fixed and accepted mobile measurements in merged.ply. The onboard video is display only.')
section(30,236,405,'05   Intended contacts and safeguards',
'Only the three GST4 seats per station and the rover wheels are intended to rest on supporting surfaces. No object contact is planned. Check all 48 spreader seats, retain raw contacts and stop on unsupported installation. Monitor mobile collisions separately from unconfirmed hull stops. The simulation uses a planar drive and approximate accessory geometry. These checks do not qualify the deck, egress, safety PLC or braking performance.')
section(474,236,405,'06   Open items before release',
'Verify the supplied rover and onboard models, charging cycle, hardware acceleration and optical calibration. Validate the exact scan grid, noise correlations and weak-return behavior. Establish real unattended control and transfer rights. Package the licensed assets and provide a tested upload, replay and download service for the required 120 hours. The existing crane and building are unchanged. No lift, arm or added survey instrument is assumed.')
for x,title,url in [(30,'P40 kit',j['lines'][0]['source_url']),(142,'P40 and tripod pairing','https://g2survey.com/leica-scanstation-p40-3d-laser-scanner-used/'),(340,'P40 scan settings','https://www.ecomexico.net/media/files/20190105_129353d13683947.pdf#page=51'),(524,'Robotnik platform',j['lines'][7]['source_url']),(726,'SICK data sheet','https://cdn.sick.com/media/pdf/5/45/845/dataSheet_S30B-2011GB_1050193_en.pdf#page=2')]:
    link(x,62,title,url)
c.showPage()
c.save()
pdf=PdfReader(p)
assert len(pdf.pages)==2
assert '620,746.25' in pdf.pages[0].extract_text()
assert 'System write-up' in pdf.pages[1].extract_text()
assert sum(len(a.get('/Annots',[])) for a in pdf.pages)==18
print(p,p.stat().st_size)
