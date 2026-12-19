"""Build the three-page GST research PDF using the bundled ReportLab and pypdf."""
from pathlib import Path
from reportlab.pdfgen import canvas
from reportlab.lib.colors import HexColor as col
from reportlab.lib.utils import simpleSplit
from pypdf import PdfReader
import json
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
p=ROOT/'output/pdf/gray-matter-gst-bom-2026-12-17-v2.pdf'
p.parent.mkdir(parents=True,exist_ok=True)
j=json.loads((HERE/'cost-ledger-v2.json').read_text())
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
    t(880,686,'17 DEC 2026     /     REV 2    /    ENGINEERING ESTIMATE',10,yellow,True,True)
    t(30,651,title,26,navy,True)
    t(30,630,subtitle,11,gray)
    box(30,38,850,1,muted)
    t(30,20,'P40 GST   /   Equipment and methods     -     Mixed tax bases. Installation and site work excluded.',9,gray)
    t(880,20,str(n)+'   /   3',10,teal,True,True)
def cash(a):
    return format(a,',.2f') if a else 'Included'
s=json.loads((HERE/'hardware-evidence.json').read_bytes())['sources']
def uri(k):
    return s[k]['url']
assert sum(r['extended_usd'] for r in j['lines'])==j['scenario_total_usd']==580784.25
assert [r['id'] for r in j['lines'] if r['unit_usd']>0]==['F1','F2','F3','M1']
mainpage(1,'Hardware bill of materials','R13  /  D1 and D2     Equipment budget in USD for 16 fixed survey stations and one mobile inspection robot. Source links are underlined.')
x=[30,64,233,269,348,433,535,880]
box(30,591,850,23,navy)
for i,key in enumerate(['Item','Make and model','Qty','Unit USD','Extended USD','Basis and source','Notes']):
    t(x[i]+5,599,key,9.4,'#ffffff',True)
y=591
for n,r in enumerate(j['lines']):
    h=40 if r['id'] in ('F1','M1') else 31
    box(30,y-h,850,h,'#eff5f5' if n%2==0 else '#ffffff')
    if r['id']=='M1':box(30,y-1,850,1,teal)
    t(35,y-13,r['id'],9.5,teal,True)
    assert wrap(69,y-12,160,r['model'],9.6,10.8,ink,True)>=y-h-4,r['model']
    t(258,y-13,str(r['quantity']),9.6,ink,False,True)
    for colx,num in [(343,r['unit_usd']),(426,r['extended_usd'])]:
        t(colx,y-13,cash(num),9.6,gray if not num else ink,False,True)
    link(439,y-13,r['basis'],r['source_url'])
    assert wrap(540,y-12,334,r['notes'],9.35,10.4)>=y-h-4,r['notes']
    y-=h
box(30,y-34,850,34,navy)
for xpos,k,num in [(42,'FIXED',j['fixed_usd']),(290,'MOBILE',j['mobile_usd']),(555,'EQUIPMENT TOTAL',j['scenario_total_usd'])]:
    t(xpos,y-21,k,9.8,'#b9e8df',True)
    t(xpos+129,y-22,'$'+cash(num),13,'#ffffff',True)
link(30,y-54,'ECB rate, 31 Dec 2025',j['fx'])
t(155,y-54,'EUR 1 = USD 1.1750. The used kit includes German VAT. The robot excludes VAT. This is a mixed-basis equipment estimate.',10,gray)
wrap(30,y-72,850,'Included rows add zero to the parent price. Availability of 16 identical calibrated kits is unconfirmed. Freight, additional tax, installation, control licenses, site utilities, network upgrades, hosting and commissioning remain unpriced. The existing hangar and crane are unchanged.',10,13,gray)
c.showPage()
def section(x,y,w,title,body):
    box(x,y-3,4,17,teal)
    t(x+13,y,title,13.6,navy,True)
    yy=wrap(x,y-22,w,body,10.65,14.1,gray)
    assert yy>y-154,(title,yy,y)
    return yy
mainpage(2,'What the estimate buys','Procurement evidence checked 17 Dec 2026. Safety bundle with D435f. S300 and VN-100 are model references pending exact supplier confirmation.')
section(30,585,401,'F1   Used industrial kit  /  R1, R13',
'Hersch lists article 827494 with a one-year Leica warranty and a recent calibration certificate. The advertised kit includes F4 to F7. Its two GEB242 packs and GKL341 differ from standard package 6009377 with four packs and a GKL311. The budget buys 16 of the listed used kits at EUR 27,360 each, plus $13,600 for F2 and F3. Confirm firmware, calibration, usable pack capacity and fleet supply.')
section(475,585,401,'M1   Safety configuration  /  R1, R13',
'Generation Robots identifies Safety as 404396-2075, SKU A-000000-07969. The selected item data lists EUR 44,950 before VAT and EUR 53,940 including VAT. The default From price of EUR 34,950 is Non-safety, 404396-2074. Select Safety to verify the order. The price is indicative. Confirm model revisions, delivery and any required harnesses by quotation.')
section(30,411,401,'M3   Camera variant  /  R2, R16',
'The January 2026 equipment sheet lists a D435f with a near-infrared filter. The original GST trial used the D435 from the Robotnik model. Both use 1280 x 720 depth and a 50 mm baseline. Their front-glass depth references differ by 0.5 mm. Verify the installed optical transform and filtered response. M3 is the replacement reference for procurement. Only one stereo camera is counted.')
section(475,411,401,'M4 and M5   Installed options  /  R2, R4',
'The dealer specifies two safety lidars and a PLC without exact part numbers. The trial uses two S300 models with the S30B-2011GB reference profile. Check the measurement interface, plug and PLC configuration. The VN-100 case matches the Rugged dimensions. Its exact variant is open and no IMU data enters registration. The conservative count is 16 + 1 + 2 + 1 = 20.')
section(30,237,401,'Limits and battery life  /  R2, R3',
'Standard Mecanum wheels carry 100 kg. Rated speed is up to 1.5 m/s. The manufacturer simulation controller is a command reference. Hardware acceleration and braking remain unknown. The 48 V, 58 Ah robot is rated up to 12 h. An actual charge cycle remains unverified. The P40 pair is rated for 5.5 h typical use. Allow up to four hours for GKL341 precharge. No in-run charging is assumed.')
section(475,237,401,'Unpriced dependencies  /  R6, R12, R13',
'The proposed 16 kits include EU leads and unused data cables. Verify local power, cable clearance, supplier software rights and unattended transfer. No external controller or added network device is assumed purchased. Site and software costs remain open. A USD 0.01 movement per euro changes this budget by $4,827.10. A clean private package and a hosted workflow remain unverified.')
for x,title,url in [(30,'Used P40',uri('used')),(119,'Leica kit list',uri('p40kit')+'#page=4'),(218,'GKL341',uri('charger')+'#page=7'),(295,'Safety SKU',uri('safety_price')),(387,'2026 sheet',uri('safety_sheet')+'#page=2'),(482,'D435 variants',uri('d435_spec')+'#page=69'),(600,'S300 data',uri('s300_current')+'#page=126'),(690,'VectorNav',uri('vectornav_production')),(785,'Controller',uri('control'))]:
    link(x,60,title,url)
c.showPage()
mainpage(3,'System write-up','D6     Autonomous P40 GST engineering trial. These methods describe the simulated system. Hardware acceptance and submission remain open.')
section(30,585,401,'01   Architecture and placement  /  R1, R4, R5',
'MuJoCo compiles the supplied hangar and physical scan scene. NVIDIA Warp accelerates fixed ray queries against the compiled geometry. Pygame displays the system. Eight heads stand on the floor and eight on the 12 m catwalk with 1.65 m nominal optical height above each deck. S10 remains retired. The rover has no arm or lift. The floor and upper views reduce dependence on long oblique rays.')
section(475,585,401,'02   Scan strategy  /  R2, R3, R10',
'Each stationary P40 takes one 120 m Normal full-dome scan at 0.8 mm per 10 m. The 80,555 points per turn are published. The 32,446 elevation rows and seam phase are inferred. The model uses a single ray per sample. Finite spots and material response require testing. Parallel acquisition is estimated at 54 min 06 s before overhead. The estimate excludes transfer, preparation and rover travel.')
section(30,411,401,'03   Position estimation  /  R7, R8',
'The object enters the measurement scene only. The planner receives measured returns and an observed-space map. Fit noisy range observations to known hangar surfaces using a coarse orientation prior. Register scans with the estimated poses and reject underconstrained fits. Filter building returns and estimated fixture envelopes. Wheel odometry and initial laser alignment provide the mobile pose estimate.')
section(475,411,401,'04   Search and stitching  /  R9, R10',
'The rover selects weak views using the measured fixed cloud, updates local free space and replans after obstructions or missed observations. At settled poses it captures full-resolution stereo depth. Mobile overlap fits refine planar poses. Rejected corrections retain odometry. The merged cloud combines fixed and accepted mobile measurements. The onboard camera replay is for display only.')
section(30,237,401,'05   Contacts and safety  /  R11, R16, R17',
'The three support seats per station and the rover wheels touch their supporting surfaces. No contact with the test object is intended. Check 48 spreader seats, log contacts and stop when clearance is uncertain. Display the station fields of view, mobile trajectory and wheel movement. No fiducial is deployed. Deck strength, safe egress, emergency stopping and the real PLC require separate validation.')
section(475,237,401,'06   Release conditions  /  R6, R12, R14, R15',
'The prototype uses a local runner. A reviewable private repository, clean installation and an authorized shareable workflow for 120 hours still need verification. AI and open services are permitted. Confirm scanner control rights, actual battery behavior and delivered hardware. Retain sensor provenance, measured pose estimates and contact logs, then independently assess one final run at both required distances.')
for x,title,url in [(30,'P40 specifications',uri('p40sheet')+'#page=2'),(200,'P40 timing',uri('p40manual')+'#page=51'),(325,'P-Series API listing',uri('api')),(507,'Robotnik platform',uri('robotnik')),(674,'Robotnik model',uri('rbkairos'))]:
    link(x,60,title,url)
c.showPage()
c.save()
pdf=PdfReader(p)
pages=[page.extract_text() for page in pdf.pages]
assert len(pages)==3 and '580,784.25' in pages[0] and 'System write-up' in pages[-1]
assert p.stat().st_size<10_000_000
assert sum(len(a.get('/Annots',[])) for a in pdf.pages)==28
print(p,p.stat().st_size)


