"""Build a local cost register and linked BOM. ReportLab is an authoring dependency only."""
import json
from pathlib import Path

from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import A4, landscape
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.utils import simpleSplit

from .hardware import sensor_config

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
DEST = ROOT/'output/pdf/hangar-bom.pdf'
fixed = sensor_config()
mobile = json.loads((HERE/'mobile_config.json').read_text(encoding='utf-8-sig'))
rgbd, lasers, imu = mobile['sensors'][:3]
knowledge = 'https://knowledge.faro.com/Hardware/Focus/Focus/'
rfq = 'https://www.faro.com/en/Products/Request-Quote'
roof = knowledge+'Inverted_-Upside-Down-_Mounting_Guidelines_for_the_Focus_Laser_Scanner'
control = knowledge+'FARO_Focus_API-LSWebAPI'
tripod = 'https://nedo.com/en/produkte/stative/industrial-line-stativ/'
power = knowledge+'Power_Block_Battery_-ACCS-PWR-0014-_for_the_Focus_and_Freestyle_2'
lancaster = 'https://www.lancaster.ne.gov/DocumentCenter/View/31425/C-26-0149-PDF#page=3'
warren = 'https://www.cityofwarren.org/wp-content/uploads/2025/07/City-Council-Meeting-March-25-2025-epacket-3.25.2025-OCR_compressed.pdf#page=512'
ecb = 'https://www.ecb.europa.eu/stats/exchange/eurofxref/shared/pdf/2025/12/20251231.pdf#page=1'
rover_price = 'https://www.generationrobots.com/en/404396-rb-kairos-indoor-autonomous-mobile-robot.html'
zivid = 'https://www.zivid.com/hubfs/User%20guides%20and%20datasheets/Zivid%202%2B%20MR60%20Datasheet.pdf'

# Name, quantity, unit, extension, sources, cost and benefit. Estimates stay separate.
station_rows = [
 ('FARO Focus Premium 200 / LS9-PU', '9', '$57,894 est.', '$521,046 est.', [('FARO specs',fixed['datasheet_url']),('US price',lancaster),('Order inquiry',rfq)],
  'Estimate uses the US pre-discount price. Parallel views reduce occlusion. 2 mm accuracy at 10 m, 3.5 mm at 25 m. Compare Core if its 100 m range suffices at the same rated accuracy.'),
 ('Nedo Carbon Line 200700','4','$2,244.60','$8,978.40',[('Nedo catalog','https://nedo.com/fileadmin/user_upload/pdfs/Prospekte_Produktinfo/Gesamtkatalog_und_Highlight/Catalogue_EN_2026_2027.pdf#page=92'),('CMTP price','https://certifiedmtp.com/nedo-carbon-line-tripod-for-laser-scanners/')],
  'Floor S01-S04. 0.54-1.65 m working height, 30 kg rating. Verify head engagement, slip and optical offset. Published price only, availability unconfirmed.'),
 ('Nedo Industrial Line 210710','4','$1,895.25','$7,581.00',[('Nedo specs',tripod),('Kara price','https://www.karaco.com/products/nedo-industrial-line-elevating-tripod')],
  'Catwalk S05-S08. Elevation improves sightlines. Count the included 3/8 in adapter once. Verify stability, deck load and walkway clearance before installation.'),
 ('S09 inverted roof support','1','GAP','GAP',[('FARO guidance',roof)],
  'Overhead sightline without another vehicle. A locking plate and approved load path are missing. No quick release. No generic substitute or cost assumed.'),
 ('Power Block ACCS-PWR-0014','9','Bundled','Included',[('Compatibility',power),('Spare price','https://www.sunbeltsales.co.uk/power-block-battery-accs-pwr-0014')],
  'One battery per LS9-PU. Verify 97.9 Wh part revision. Spare reference GBP 565 excluding VAT. No additional packs or automated swaps assumed.'),
 ('PowerDock ACCS-PWR-0013','9','Bundled','Included',[('US bundle',lancaster),('Spare price','https://www.sunbeltsales.co.uk/focus-battery-charging-dock')],
  'One dock and supply per LS9-PU. Verify regional power and part revision. Spare dock reference GBP 510 excluding VAT. Service between runs only.'),
 ('FARO automation option','9','RFQ','RFQ',[('API terms',control),('FARO quote',rfq)],
  'Request interface entitlement per unit. Confirm partner rights, startup, scan automation and file decoding. License quantity and sharing permissions unresolved.'),
]
mobile_rows = [
 ('Robotnik RB-KAIROS AMR','1','EUR 34,950 est.','$41,066 est.',[('Robotnik sheet',mobile['datasheet_url']),('Dealer price',rover_price),('Base RFQ',mobile['order'])],
  '100 kg rating. Sideways motion helps in tight aisles. Dealer starting price before VAT. Includes CPU, 5G, safety PLC and battery. Verify revision. No additional inspection returns.'),
 ('Robotnik charging station','1','Bundled','Included',[('Dock sheet',mobile['power']['dock_url'])],
  '1,200 W, 543 x 359 x 435 mm. Verify supply, anchors, clear approach and charge curve. No charge time inferred from input wattage.'),
 ('RealSense D435 RGB-D','1','Reference','Included',[('RealSense',rgbd['datasheet_url'])],
  'Vendor robot geometry reference. Navigation only. Count the stereo product once. No individual cost per camera inside it. Confirm current supplied variant.'),
 ('SICK S300 safety scanners','2','Reference','Included',[('SICK sheet',lasers['datasheet_url'])],
  'Two housings. S30B-2011GB / 1050193 is a provisional reference. Navigation proximity tests do not validate a safety function.'),
 ('VectorNav VN-100 IMU','1','Reference','Included',[('VectorNav',imu['datasheet_url'])],
  'Geometry only. Exact installed model and interfaces require confirmation. No inertial pose or direct measurement contribution assumed.'),
 ('Transfer and processing host','1 site','GAP','GAP',[('FARO WLAN',knowledge+'Connecting_to_the_Focus_using_WLAN'),('Host proxy',lancaster)],
  'FARO COMP0123X64 notebook list $6,945 per unit as a price comparison only. Industrial host, site network, storage, power protection and throughput remain unqualified.'),
 ('Installation and safety','1 site','GAP','GAP',[('Mount guidance',roof)],
  'Open scope includes load-rated interfaces, retained fasteners, power supplies, cable routes, safety validation and site survey. No added fiducials or changes to existing crane.'),
]
upgrade_rows = [
 ('Zivid 2+ MR130 / ZVD2P-MR130','0','RFQ','Excluded',[('Zivid sheet',zivid.replace('MR60','MR130')),('Zivid RFQ','https://www.zivid.com/en/quote-request')],
  'Simpler first alternative. Test a fixed upward view at 1.30 m focus before adding lift mass. Requires an industrial upward mount, clear optics, power and calibrated poses.'),
 ('Zivid 2+ MR60 / ZVD2P-MR60','0','RFQ','Excluded',[('Zivid sheet',zivid),('Zivid RFQ','https://www.zivid.com/en/quote-request')],
  'One possible head for close, stationary views. 1 kg, optimal 350-900 mm, 570 x 460 mm view at 600 mm. Gains require registered overlap and safe access.'),
 ('Teledyne FLIR PTU-5','0','$4,260 ref.','Excluded',[('445-0005-01-00','https://oem.flir.com/products/ptu-5/?model=445-0005-01-00'),('Tek Gear','https://www.tekgear.com/ptu-5.html')],
  'Absolute encoders, 0.1 deg pointing accuracy, internal controller. Indexed unit-line price only. Check package and cables. Two axes cannot reach around an obstruction.'),
 ('FLIR side bracket 261-2664-00','0','$48 ref.','Excluded',[('FLIR bracket','https://oem.flir.com/products/261-2664-00_side-mount-payload-bracket/?model=261-2664-00'),('Tek Gear','https://www.tekgear.com/pan-tilt/ptu-accessories.html')],
  'Side fit for upward aiming. Limit 1.36 kg per side leaves ~0.36 kg before MR60 interface and cable loads. Exact CG envelope and anti-rotation mounting unverified.'),
 ('LINAK ELEVATE LC3E0009DK','0','RFQ','Excluded',[('LINAK manual','https://cdn.linak.com/-/media/files/user-manual-source/en/techline-elevate-kit-user-manual-eng.pdf#page=11')],
  'Rejected for the light head. The 900 mm kit needs at least 100 N for reliable positioning. No mobile-rated lift, stabilization or verified attachment is selected.'),
 ('Moving data and power path','0','GAP','Excluded',[('PTU manual','https://flir.netx.net/file/asset/13941/original/attachment/'),('MR60 specs',zivid)],
  'A qualified moving 10 GigE harness, 24 V supply, host and calibration are open. PTU Ethernet controls the positioner and does not document a 10 GigE camera path.'),
]

INK='#122d42'
TEXT='#22394b'
TEAL='#006958'
MUTED='#456473'
AMBER='#994609'
W,H=landscape(A4)


def line(x,y,s,size=10,color=TEXT,bold=False,url=None):
    font='Helvetica-Bold' if bold else 'Helvetica'
    c.setFillColor(HexColor(color))
    c.setFont(font,size)
    c.drawString(x,H-y,s)
    if url:
        width=c.stringWidth(s,font,size)
        c.linkURL(url,(x,H-y-2,x+width,H-y+size),relative=0)
        c.setStrokeColor(HexColor(color))
        c.setLineWidth(.4)
        c.line(x,H-y-1,x+width,H-y-1)


def block(x,y,s,width,size=10,leading=13,color=TEXT,bold=False):
    for row in simpleSplit(s,'Helvetica-Bold' if bold else 'Helvetica',size,width):
        line(x,y,row,size,color,bold)
        y+=leading
    return y


def rect(x,y,w,h,color):
    c.setFillColor(HexColor(color))
    c.rect(x,H-y-h,w,h,fill=1,stroke=0)


def page(num,title,sub):
    rect(0,0,W,5,TEAL)
    line(34,32,'GRAY MATTER     /     HANGAR SCAN CHALLENGE',9,TEAL,True)
    line(643,32,'ENGINEERING REVIEW     /     17 DEC 2026',8,AMBER,True)
    line(34,67,title,24,INK,True)
    line(34,88,sub,10.5,MUTED)
    rect(34,551,W-68,1,'#c2d3d6')
    line(34,572,'PROVISIONAL    /    Open procurement and validation items remain. Underlined text links to sources checked 17 Dec 2026.',8.5,MUTED)
    line(W-70,572,'0%d / 04'%num,9,TEAL,True)


def table(rows):
    x=[34,196,232,305,379,465,W-34]
    rect(34,104,W-68,24,INK)
    for left,t in zip(x,['Component','Qty','Unit price','Extended','Source','Notes and premium justification']):
        line(left+6,120,t,8.7,'#ffffff',True)
    y=128
    for i,row in enumerate(rows):
        if i%2==0:
            rect(34,y,W-68,44,'#eef4f5')
        for j,t in enumerate(row[:4]):
            end=block(x[j]+6,y+14,t,x[j+1]-x[j]-10,9.1,11,AMBER if t=='GAP' else INK,j==0)
            assert end<=y+47,(t,end-y)
        for k,(label,url) in enumerate(row[4]):
            line(x[4]+6,y+14+k*13,label,8.7,TEAL,url=url)
        end=block(x[5]+6,y+13,row[5],x[6]-x[5]-12,9.05,11)
        assert end<=y+47,(row[0],end-y)
        y+=44


def note(y,title,body,url=None):
    line(34,y,title,11.2,TEAL,True,url=url)
    end=block(34,y+17,body,W-68,10,12.5)
    assert end<=550,(title,end)


def build():
    global c
    DEST.parent.mkdir(parents=True,exist_ok=True)
    c=Canvas(str(DEST),pagesize=(W,H),pageCompression=1,invariant=1)
    c.setTitle('Gray Matter | Hangar acquisition hardware and system description')
    c.setAuthor('Gray Matter')
    page(1,'Fixed acquisition hardware','Raised S01-S09  /  Four floor, four catwalk, one inverted roof position. S10 retired. USD unless otherwise stated.')
    table(station_rows)
    note(458,'Priced support subtotal     $16,559.40',
         'Eight tripod price references only. The roof support, all sensor quotes, transport, installation, software, taxes and site services remain open. No complete installed total is available.')
    note(508,'Scanner estimate only     $521,046 before discounts     /     RFQ required',
         'FARO Jan 2026 US price before discounts. The $41,812 promotional line implies $376,308 for nine. Warren Feb 2025 priced two at $83,990, or $377,955 for nine. Neither discount is assumed. Battery, dock, supply, case, 64 GB card and calibration certificate included.',warren)
    c.showPage()
    page(2,'Mobile platform and infrastructure','The robot is a navigation and planning candidate. Only the nine fixed heads supply the stitched object cloud.')
    table(mobile_rows)
    note(458,'Base proxy     $41,066 at the ECB reference rate of 1.175 USD/EUR on 31 Dec 2025',
         'The listing matches 48 V, 58 Ah and the dock, but gives six hours versus up to 12 h on the current sheet. Each 0.10 USD/EUR change shifts the estimate by $3,495. Confirm revision and price by RFQ. No freight, duties or options included.',ecb)
    note(508,'Sensor count     9 acquisition heads / up to 13 products in the conservative inventory',
         'Counting the bundled navigation package once gives 10. Counting one RGB-D unit, two safety scanners and one IMU separately gives 13. Both fit the cap of 20. A dock is included once. Confirm the delivered sensor revisions and any extra perception systems.')
    c.showPage()
    page(3,'Close inspection upgrade','Excluded from the active configuration and costs. No arm, lift, stabilizers, powered pointing stage or inspection head is installed.')
    table(upgrade_rows)
    note(407,'Reach gate',
         'At a 2.012 m surface, the MR130 needs a 0.712 m optical height at focus. The MR60 needs 1.112-1.662 m at its optimal distances. This example cannot set a test target. Verify head orientation and actual clearance from measurements.')
    note(455,'Accuracy gate',
         'At 600 mm, 0.1 deg rotation alone moves a point about 1.05 mm. Low point noise cannot establish a world pose. Verify loaded settling, independent controls, common features, hand-eye calibration and registration error before combining any camera returns.')
    note(503,'Selection gate',
         'Choose at most one camera. Verify braking, dynamic loads and pose feedback. If a lift is required, qualify a mobile-rated unit and the anti-tip strategy separately. Count the extra camera only if installed. No hardware was purchased.')
    c.showPage()
    page(4,'System description','Simulation architecture, acquisition and registration  /  Technical evidence and outstanding submission requirements')
    sections=[
        ('01    Search and acquisition',
         'MuJoCo traces the uploaded object and the known closed hangar. Nine commercial scanner heads acquire first returns from independent viewpoints. A full turn spans 360 deg in azimuth and two 150 deg vertical sweeps. The roof head faces down. The local Pygame interface presents the simulation.'),
        ('02    Sampling and power',
         'A 1/32 raster contains 1,280 x 533 directions per head. Preview strides are computational shortcuts and receive no extra speed credit. At 32 W per head the array draws 288 W while scanning. A 97.9 Wh pack supports about 3.06 h at that draw in an ideal energy calculation. No automatic charging is assumed.'),
        ('03    Position estimation and stitching',
         'The registration stage receives angular grids and noisy ranges. It tests upright and inverted orientations and fits the known walls and floor with a coarse mounting direction prior. It rejects insufficiently constrained estimates. Estimated transforms place foreground measurements in one metric, Z-up frame.'),
        ('04    Cloud and mobile handoff',
         'The planner uses the stitched binary XYZ PLY. A separate check limits motion to space supported by measured rays. MuJoCo tests the permitted route using noisy odometry and proximity sensors. The robot holds or stops at unknown space. Only fixed returns enter the cloud.'),
        ('05    Contacts and hardware limitations',
         'Check fixed-head intersections before scanning. Mobile contacts use a separate physics scene. Distinguish the planned route from executed motion. Unverified tripod and roof supports are absent. The head uses a local third-party dimensional fit. Resolve asset rights before sharing.'),
        ('06    What remains unverified',
         'Confirm autonomous API access, scan-cycle timing, battery charging, interference, roof attachment and mobile clearance. No full-coverage time or 3 mm coverage result is claimed. Publish only after hardware, asset, safety, hosting and reproducibility checks.'),
    ]
    for i,(title,body) in enumerate(sections):
        y=121+70*i
        line(34,y,title,12,TEAL,True)
        end=block(34,y+17,body,W-72,10.4,13)
        assert end<=y+60,(title,end-y)
    line(34,536,'FARO scan settings',9,TEAL,True,fixed['profiles_url'])
    line(169,536,'Automation access',9,TEAL,True,control)
    line(301,536,'Inversion constraints',9,TEAL,True,roof)
    line(449,536,'Robotnik base',9,TEAL,True,mobile['industrial'])
    c.showPage()
    c.save()
    register={'review_date':'2026-12-17','complete_total_usd':None,
              'support_price_references_usd':round(4*2244.60+4*1895.25,2),
              'rfq_comparisons_only':{
                  'LS9-PU':{'list_usd':57894,'qty':9,'extension_usd':9*57894,
                            'promo_case_usd':9*41812,'source':lancaster,
                            'two_unit_quote_usd':83990,'extrapolated_usd':9*83990/2,'second_source':warren},
                  'RB-KAIROS':{'from_eur_ex_vat':34950,'source':rover_price,'fx_2025_12_31':ecb,
                               'usd_per_eur':1.175,'estimate_usd':round(34950*1.175,2),
                               'usd_change_per_0.10':3495,'revision_confirmed':False}},
              'columns':['item','qty','unit','extended','source_links','notes'],
              'fixed':station_rows,'mobile':mobile_rows,'excluded':upgrade_rows}
    (HERE/'bom.json').write_text(json.dumps(register,indent=2)+'\n',encoding='utf-8')


if __name__=='__main__':
    build()
    print(DEST)

