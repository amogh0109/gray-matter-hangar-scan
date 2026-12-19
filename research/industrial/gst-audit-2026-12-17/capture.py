"""Freeze an offline source audit and price ledger without opening any runs or meshes.
Execute only for a new dated audit. Write separate artifacts, never runner inputs.
"""
import hashlib
import json
from pathlib import Path
from decimal import Decimal

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
def load(f):
    return json.loads((ROOT/f).read_text(encoding='utf-8-sig'))

def save(name,d):
    (HERE/name).write_text(json.dumps(d,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')

def main():
    mobile=load('rebuild/mobile_config.json')
    p=load('research/industrial/p40-used.json')
    layout=load('research/industrial/trial-p40-gst.json')
    assert p['station_ids']==layout['station_ids'] and 10 not in p['station_ids']
    assert len(set(p['station_ids']))==16 and sum(s['quantity'] for s in mobile['sensors'])==4
    assert list(p['profiles'].values())==[[80555,32446]]
    assert 'GDF323' in layout['support_reference']
    audit=dict(accessed='2026-12-17',layout='trial-p40-gst',release_approved=False,
        use='Documentation only. Any unverified field remains an acceptance check. No station origins or truth files.',
        count=dict(fixed=16,commercial_mobile_navigation_products=4,conservative_total=20,spare=0,
                   onboard_integrated_product_interpretation=17,
                   note='Integrated accessory cameras, IMUs and wheel sensing are not additional commercial products. No extra localization equipment allowed without recounting.'),
        evidence_policy='Full native depth and fixed scan. No reference-derived observations or localization. RGB JPEG stream is visualization only.',
        source_index={})
    p['original_status']=p.pop('status')
    p['mount']=dict(tripod='GST120-9 667301',tribrach='GDF323 777970',star='GST4 332200',
                    sources=layout['accessories'],orientation='upright',reference_height_m=1.4,
                    installed_eye_above_floor_m=1.65,qualification='Commercial pairing, geometric assumptions and seating tests only')
    p['geometry']='Field manual -55 to +90 elevation. Logical row count rounded to 32446. Azimuth k*2pi/80555 and elevation -55 deg + (j+0.5)*2pi/80555. Phase is assumed.'
    p['field_manual']='https://echosurveying.com/docs/Leica_ScanStation_P40_P30_Laser_Scanner_Field_Manual.pdf#page=112'
    p['quantity']=16
    p['power'].update(typical_w=60,max_w=95,typical_scan_wh=54.1,peak_bound_wh=3246*95/3600,source='https://echosurveying.com/docs/Leica_ScanStation_P40_P30_Laser_Scanner_User_Manual.pdf#page=117')
    p['timing'].update(physical_grid_direction_count=80555*32446,all_stations_count=80555*32446*16,
        verified_full_clock=False,physical_wall_clock_required='parallel scan + sequential startup, waits, transfer, estimation, route planning and mobile acquisition through final sample')
    p['noise']['systematic_model']='One normal variate per station scales 1.2 mm and 10 ppm together. Independent angular error per ray and independent distance scatter. No beam integration. Interpretation not experimentally calibrated.'
    p['model_asset']='research/industrial/p40-gst.glb'
    p['notes']='active=false inherited from legacy procurement note. Current runner explicitly loads the named engineering trial. Audit file is not executable.'
    mobile['power'].update(pack_nominal_wh=2784,ideal_1200W_empty_to_full_h=2.32,
        caution='Arithmetic assuming all 1200 W reaches cells. No measured charging time or SOC model. No in-run dock.')
    d,s,i=mobile['sensors']
    d.update(product_url='https://www.realsenseai.com/products/stereo-depth-camera-d435/',nominal_min_z_m_at_max_resolution=.28,
             physical_depth_grid=[1280,720],assumed_baseline_m=.05,display_camera_only=True,
             acquisition_policy='Stop-only Z16, all pixels. No RGB registration. Approximate optical alignment and common errors.')
    s.update(measurement_source='https://www.sick.com/media/docs/3/13/613/operating_instructions_s300_safety_laser_scanner_en_im0017613.pdf#page=126',
             measured_output='RS-422 CMS',vendor_medium_range_limit_m=2,
             systematic_mm=20,combined_error_mm_by_sigma=[28,36,44,52,60],acquired_rays=541,control_hz=10,
             caveat='Vendor bounds through 2 m only. Runtime uses 30 mm independent sigma out to 8 m. 8 m warning field at 15% reflectivity is not a rated safety field. System plug separate for standalone purchases.')
    i.update(product_brief='https://www.vectornav.com/docs/default-source/product-brief/vn-100-product-brief.pdf#page=2',
             fov='not applicable, inertial',range_accel_g=16,range_gyro_deg_s=2000,
             max_imu_hz=800,angular_resolution_deg=.001,gyro_noise_deg_s_sqrtHz=.0035,
             accel_noise_mg_sqrtHz=.14,used_for_estimation=False,
             caveat='No simulated data or order variant established. Nominal family values do not add a measurement to the pipeline.')
    mobile['wheel_encoder']=dict(role='built-in estimated odometry',channels=4,control_hz=10,
        angular_noise_model='Per-wheel Gaussian scale error sigma 0.002. Native encoder quantization and slip model unverified.',
        resolution_ticks=None,commercial_product_additions=0)
    audit.update(fixed=p,mobile=mobile)
    files=['AGENTS.md','CHALLENGE.md','RULES.md']+['rebuild/'+n for n in
        'app.py desktop.py web.py runner.py viewer.js p40_trial.py native.py native_sensor.py native_stream.py engine_registration.py engine_scene.py engine_contacts.py mobile.py mobile_clearance.py mobile_explore.py mobile_physics.py mobile_rig.py mobile_scan.py mobile_scan_registration.py mobile_scan_refine.py mobile_scan_sensor.py robot_camera.py mobile_config.json mobile_assets/sources.json requirements.txt'.split()]+['research/industrial/'+n for n in
        'p40-used.json trial-p40-gst.json p40_gst.py p40_gst_checks.py check_p40_gst.py p40-gst.glb'.split()]
    audit['source_index']={f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest() for f in files}
    save('sensor-evidence.json',audit)
    roster=[]
    def row(group,name,qty,unit,basis,source,notes,ref=None):
        roster.append(dict(group=group,model=name,quantity=qty,unit_usd=unit,extended_usd=qty*unit,basis=basis,
                           source_url=source,notes=notes,standalone_comparison_usd=ref))
    row('Fixed','Leica ScanStation P40 827494',16,32500,'Used estimate',p['usd_source'],
        'Used head proxy. At 10 m the 0.8 mm mode offers about 3.87 times the local sample density of the earlier FARO at equal incidence. Fleet stock and kit contents remain open.')
    row('Fixed','Leica GST120-9 667301',16,540,'Leica store',layout['accessories']['tripod'],
        'Heavy wood tripod for stability under a 13.05 kg loaded scanner. Verify combined head and tribrach load before use.')
    row('Fixed','Leica GST4 332200',16,310,'Leica store',layout['accessories']['star'],
        'One spreader per station restrains the feet on hard surfaces. Deck strength, personnel access and retention require site checks.')
    row('Fixed','Leica GDF323 777970',16,440,'Leica store',layout['accessories']['tribrach'],
        'Leveling and locking. Allow only when absent from the head package.')
    row('Fixed','Leica GEB242 793975',32,575,'Hexagon store','https://shop.hexagonmi.com/na/en_AD/USD/Catalogue/Laser-Tracker/Electronics/Batteries/GEB242-Lithium-Ion-Battery/p/793975',
        'Two installed per scanner. Same OEM article as the P-series list. Exclude if supplied and capacity-tested with the used head.')
    row('Fixed','Leica GKL341 799187',16,1290,'Leica store','https://shop.leica-geosystems.com/reality-capture/accessory/rtc/gkl341-charger-pro-5000/buy',
        'One per head for parallel precharge. Includes power cable. Exclude if supplied. No unattended recharge in mission.')
    row('Mobile','Robotnik RB-KAIROS 100 kg Mecanum',1,41066.25,'Dealer starting price','https://www.generationrobots.com/en/404396-rb-kairos-indoor-autonomous-mobile-robot.html',
        'One mobile platform adds stopped close views without moving fixed heads. EUR 34,950 at USD 1.175 per EUR. Safety pack price uplift and exact supplied revision are open.')
    row('Mobile','48 V 58 Ah pack and 1,200 W dock',1,0,'Bundled',mobile['industrial'],
        'Included in platform estimate. Dock parked out of scene and unused. Charge time and usable capacity unverified.')
    row('Mobile','RealSense D435',1,0,'Bundled','https://www.realsenseai.com/products/430-series/',
        'Stereo depth at settled stops. USD 375 standalone comparison. Installed revision unverified. No second RGB sensor counted.',375)
    row('Mobile','SICK S300 Expert 1050193',2,0,'Bundled','https://www.newark.com/sick/s30b-2011gb/safety-laser-scanner-270-beam/dp/03AM5951',
        'Opposed navigation views. USD 6,866.56 each standalone. No duplicate charge. Safety package, exact type and plugs need confirmation.',6866.56)
    row('Mobile','VectorNav VN-100 family',1,0,'Bundled',mobile['industrial'],
        'IMU in the manufacturer description. Geometry only, no simulated measurement. Variant and separate price unverified.')
    row('Mobile','CPU i7, router, PLC, wheel sensing',1,0,'Bundled',mobile['industrial'],
        'Base functions, no separate purchased positioning product. Confirm CPU, safety configuration and encoder revision.')
    total=sum(Decimal(str(row['extended_usd'])) for row in roster)
    assert total==Decimal('620746.25')
    save('cost-ledger.json',dict(accessed='2026-12-17',scenario='Indicative used heads treated as bare. All six fixed line items counted once. Mobile sensors and dock bundled with base at starting price.',
        fx='https://www.ecb.europa.eu/stats/exchange/eurofxref/shared/pdf/2025/12/20251231.pdf#page=1',
        fixed_usd=579680,mobile_usd=41066.25,scenario_total_usd=float(total),if_tribrach_packs_charger_included_usd=574666.25,
        installed_total_usd=None,notes='Do not add optional price comparisons. Unknown freight, tax, licensing, safety premium, installation, control, calibration, site, utilities and hosting costs. No crane modification, arm, lift or added active reference equipment priced or assumed.',lines=roster))
    print(len(files),len(roster),total)

if __name__=='__main__':
    main()
