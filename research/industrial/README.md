# Industrial hardware research

## 2026-12-17 · Scope and evidence

Amogh's [industrial-only rule](../../AGENTS.md) applies to all future hardware, including ancillary parts. The [organizer's requirements](../../CHALLENGE.md) still apply. This is a research register. No purchase, installation or deployment is authorized.

| Workstream | Research record |
|---|---|
| Compact omnidirectional carrier and drive | [Base](base.md) |
| Vertical lift and pan/tilt | [Motion](motion.md) |
| Fixed and mobile measurement products | [Sensing](sensing.md) |
| Infrastructure, compute, power, communications, safety and installation | [Integration](integration.md) |

The workstreams are being recorded independently. An absent record is pending. Treat cross-product fit as open until the exact variants and bundles agree. Count recurring parts by installed quantity, alternatives once per selected option and included items only with their parent.

**Eligible** requires current manufacturer evidence of industrial intent, exact variant and a buying or RFQ path. **GAP** means the missing evidence or interface blocks use. **Excluded** preserves a rejection and its reason. Availability alone establishes no accuracy, safety or integration result. Preserve dated decisions and corrections in these records and [the experiment history](../../EXPERIMENTS.md).

The comparison is raised S01–S09 including inverted S09, with S10 retired. The earlier six-axis preview, mast concept film, assumed brackets and prior scanner models are historical. Use measured returns and estimated poses only. Compare whole-object coverage within 3 mm on consistent samples.

## 2026-12-17 · Consolidated supplier shortlist

**Whole-object surface coverage within 3 mm was [62.9424% on the 787](../../analysis/history/20261216-225222-721280-9-faro-scanners-raised-catwalk-roof-center-targeted-full-resolution.json) in the historical simulation.** All four reports are now present. No new measurement. **No complete installation is cleared.** The following is a request for technical and price information. Named products have industrial evidence and a sales route in the linked reports unless marked GAP. Quantities are provisional. Request USD unit prices, option codes, lead time, included parts, drawings, CAD and display rights for each. No complete cost estimate is supported. Sources accessed 2026-12-17.

| Qty | Supplier request | Decision and release condition |
|---|---|---|
| 9 | FARO [Focus Premium 200](https://www.faro.com/en/Products/Hardware/Focus-Laser-Scanners) with automation option, [quote](https://www.faro.com/en/Products/Request-Quote) | S01–S09 only. Current inquiry replaces historical Premium 350 assumption. Require [API approval](https://knowledge.faro.com/Hardware/Focus/Focus/FARO_Focus_API-LSWebAPI), permitted distribution, unattended rescan and export evidence |
| 4 + 4 + 1 GAP | Nedo [200700 floor](https://www.lepont.fr/5810-trepied-universel-leger-carbone-scanner-3d-nedo-6931747334841.html) and [210710 catwalk](https://www.karaco.com/products/nedo-industrial-line-elevating-tripod), S09 overhead assembly unresolved | Verify coupling, footprint, vibration, working height, deck access. [FARO requires a custom inversion plate](https://knowledge.faro.com/Hardware/Focus/Focus/Inverted_-Upside-Down-_Mounting_Guidelines_for_the_Focus_Laser_Scanner) and prohibits quick release. Block S09 until an eligible complete system is documented or revise layout and remeasure |
| Up to 9 packs, 1–9 docks if needed | FARO [ACCS-PWR-0014 and ACCS-PWR-0013](https://knowledge.faro.com/Hardware/Focus/Focus/Power_Block_Battery_-ACCS-PWR-0014-_for_the_Focus_and_Freestyle_2) | Deduct bundled units. GAP for continuous 19 V supply, regional cords, charging cycle and overhead access |
| 1 package | Woosh [OSH100-CLT-OMNI-S](https://www.wooshrobot.com/en/products/osh100-omni-s), [package quote](https://www.wooshrobot.com/en/contact.html?product=OSH100-CLT-OMNI-S) including column, navigation, battery and itemized automatic dock | 503 mm width applies to bare base. Require assembled height, stroke, load vs offset, deflection, hold, auxiliary power and exact dock. No second lift or presumed stabilizers |
| 1 + 1 provisional | Teledyne FLIR [PTU-5 445-0005-01-00](https://oem.flir.com/products/ptu-5/?model=445-0005-01-00) with [261-2664-00 side bracket](https://oem.flir.com/products/261-2664-00_side-mount-payload-bracket/?model=261-2664-00) replacing top bracket | Enables upward orientation on paper. Only 0.36 kg nominal remaining on one side after head. Mounts, inertia, cable torque, control leads and separate 10G path GAP |
| 1 head, 1 board, 1 cable pair | Zivid [2+ MR60 ZVD2P-MR60](https://www.zivid.com/zivid-2-plus-mr60), [ZVDA-CB02](https://shop.zivid.com/products/calibration-board-20mm), [ZVDA-CBL-ETH-5M](https://shop.zivid.com/products/data-cables-ethernet), [ZVDA-CBL-PWR-5M](https://shop.zivid.com/products/extension-and-spare-power-cables), [quote](https://www.zivid.com/en/quote-request) | Stopped close inspection. No verified PTU coupling, mobile DC supply, world-frame accuracy or deployed reach. Count accessories once |
| 1 provisional | Aetina [AIE-KX13-1-A2](https://www.aetina.com/products-detail.php?i=514), [quote](https://www.aetina.com/about-inquiry.php) | Local 10 GbE capture. Verify SDK, SSD, cooling, enclosure, wiring, timing and actual power. Omit if existing compute qualifies |
| 1 survey AP, 0–1 switch | Moxa [AWK-3252A-US](https://moxa.com/en/products/industrial-network-infrastructure/wireless-ap-bridge-client/wlan-ap-bridge-client/awk-3252a-series/awk-3252a-us), [EDS-G205-1GTXSFP](https://www.moxa.com/en/products/industrial-network-infrastructure/ethernet-switches/unmanaged-switches/eds-g205-series) | Site survey determines infrastructure and antennas. Verify base Wi-Fi before adding a client. No safety dependence on wireless |
| 1 each provisional, 1 trial set | Leica [Nova TS60 0.5″](https://leica-geosystems.com/en-us/products/total-stations/robotic-total-stations/leica-nova-ts60) and [GPH1P 555631](https://shop.leica-geosystems.com/survey/accessory/geosystems/leica-gph1p-single-prism-precision-reflector/buy), Laserscanning Europe [Flexi 030-30112-02](https://shop.laserscanning-europe.com/Laser-Scanner-Reference-Sphere-Set-Flexi-Set-incl-6-reference-sphere-pedestals) | Pre-survey only. Six passive targets are a trial set. GAP for stands, calibrated transfer, network geometry, independent hold-outs and live rover registration |

### Mutually exclusive investigations

- **Simpler underside check first.** One [Zivid 2+ MR130 ZVD2P-MR130](https://www.zivid.com/hubfs/User%20guides%20and%20datasheets/Zivid%202%2B%20MR130%20Datasheet.pdf) with [ZVDA-CB01](https://shop.zivid.com/products/calibration-boards) on a fixed upward mount on the [bare OSH100-OMNI-S](https://www.wooshrobot.com/en/contact.html?product=OSH100-OMNI-S) could omit the lift and PTU for the specific **2.01 m** horizontal underside. At vertical aim, 2.01 − 1.30 = **0.71 m optical height** at focus. A 0.61–1.01 m height puts the surface inside the 1.00–1.40 m Omni optimum. A lower 0.40 m example gives 1.61 m standoff, in the 0.8–2.7 m working range but outside that optimum. Optical heights are estimates, never inferred from deck height. **GAP** for approved mount, aperture clearance, visibility, calibration and whole-object performance. Fixed aim limits oblique views and close work.
- **Other substitutions, zero in primary.** [PhoXi Gen3 M Red](https://ai.photoneo.com/phoxi-3d-scanner-m-gen3-red) instead of MR60 if optics and envelope fit. [RB-KAIROS](https://robotnik.eu/products/mobile-manipulators/rb-kairos/) standard AMR instead of Woosh if documented interfaces outweigh its larger footprint. Only on a bare carrier, [LINAK LC3E0009DK](https://www.linak.com/products/lifting-columns/elevatekit) or [EWELLIX LIFTKIT-0S-900-11TX-601](https://medias-at.schaeffler.com/en/c/7thAxisForRobots) would require a fresh load and mounting study. No interchangeable lift or leg kit established.

### Release gates

1. **Sensor cap remains open.** Nine fixed plus one mobile head gives 10. Reserve one survey instrument conservatively, giving 11 before base and safety products. Under [R4](../../CHALLENGE.md) count integrated sensors with their commercial parent. If the entire navigation suite qualifies as one product, the provisional count is 12. If sold separately, count each applicable lidar, camera, ultrasonic or other perception product. Count any added safety scanners individually. Passive targets are exempt. Confirm actual package and classification before claiming compliance with 20.
2. **Power and accessories.** [Integration register](integration.md) lists conditional radio, cabinet, DC, connector and protective products plus missing parts. Provisional 212.25 W allowance for head supply, PTU and computer alone exceeds one 120 W converter. Obtain a supported power system, cable route, independent stopping logic, logged free-space observations, full swept-volume protection and evidence of parked rigidity. No validated automatic supports.
3. **Evidence before reuse.** Resolve mechanical drawings, safety, control licenses and calibrated pose uncertainty first. Then compare identical whole-object samples with realistic sensory and registration errors. Never use the illustrative test height or evaluation truth as a planning input.


### 2026-12-18 · Rover scanner pre-approval

[Rules, count and evidence for tilt versus a mobile arm](rover-manipulator-rules-20261218.md). Both motion types allowed in principle. Additional head exceeds the conservative release 07 reservation. No installation approved.

### 2026-12-18 · Rover inspection scanner shortlist

[Zivid 2+ MR130 for a tilt study or MR60 for a close wrist](rover-scanner-options-20261218.md). One head only. Includes RFQ and CAD links, OA111 kit, motion, precision and power limits. Integration remains open.

- 2026-12-18 · [Safety rover tilt versus factory UR7e wrist mounting](rover-mount-options-20261218.md). PTU-5/MR130 interfaces unverified. RB-KAIROS+ and OA111/MR60 have documented flange support. Power, count and integration remain open.

- 2026-12-18 · [Release 07 viewer audit and controlled rover study](rover-planning-options-20261218.md). Compare software first on the unchanged camera. Separate parked and moving trials for tilt and six-axis options. Both installations remain unverified.

### 2026-12-17, Central · Bounded relocation and moving-head experiments

[Release 07 handoff tests and evidence](view-options-20261217.md) compare five empty-hangar GST setups, measured support loss, 67 recorded camera exposures, repeated versus displaced returns and optical gates. Original instruments and outputs preserved. No acquisition or deployment.

- 17 December 2026 Central · [Release 07 comparative mount screen](rover-arm-screen-20261217.md). Bounded UR7e and UR12e MuJoCo tests with measured targets versus tilt direction limits. The MR130 working interval had the most opportunities. No configuration approved.

- 2026-12-18 · [Release 08 MR130 sensor, measured registration and P40 repeat calibration](release08/sensor.md) records the public MR130 file-camera fit, all-pixel settings, CAD orientation, noise assumptions, CPU/Warp parity and open laboratory and hardware checks.

- 2026-12-18 Central · [Release 08 UR12e robot integration and tests](release08/robot.md). Vendor model, estimated FK/IK, arm and wheel controls, sweep witness records and moving wrist restriction. [Parked bench evidence](release08/robot-bench.json). Physical readiness remains open.


- **2026-12-18 · [Release 08 wrist, hardware inventory and supply audit](release08/hardware.md).** Fifteen P40s, four reserved RB-KAIROS+ devices, one Zivid 2+ MR130, 20 products total. OEM CAD [builder](release08/build_wrist.py), [seat and moving clamp regression](release08/check_wrist.py), [inventory](../../rebuild/r08_inventory.json). Retain nominal flange and limited roll. Unqualified power, harness, safety and delivery remain GAP.

- **2026-12-18 · [Release 09 continuous sensing, MR130 constraints and registration diagnosis](release09/hardware.md).** Actual R08 frame rejection statistics, full-native motion restrictions, continuous Photoneo and LMI commercial alternatives, Creaform exclusion, timing/calibration/20-device checks and proposed measured-only experiments. Procurement and integration eligibility remain distinct.
- 2026-12-18 · [R09 MR130 sequential registration and moving-sensor constraints](release09/sensor.md). Actual archived frame rejection audit, two measurement-only pose-estimation approaches, withheld fixed sweep validation, product-specific capture limits and integration contract.

- **2026-12-18 · [R09 fixed-density and viewpoint research](release09/fixed-density.md).** Actual paired P40 calibration and repeat results, native angular spacing and precision limits, documented Leica P40 distance-to-object detail controls, proposed bounded measured-only comparisons, phase and physical relocation gaps, and power/storage costs under 20 sensors.

- **2026-12-18 · [R09 higher-density terrestrial scanner alternatives](release09/tls-alternatives.md).** Trimble X12 High x10 official native mode and RIEGL VZ-600i selectable shot steps, range/angle accuracy, FoV, real sourcing and supported fixture options. Z+F 5016A/5024, RTC700, SX12, Surphaser and MS60 screened. Two shortlist products for separate bounded characterization, no selection as live hardware.

- **2026-12-18 · [R09 VZ-600i one-for-one qualification](release09/vz600i-qualification.md)** and [inactive inventory/profile](release09/vz600i-candidate.json). Exact RIEGL SKU, OEM tripod/adapter/star and dual-charge system, finer candidate grid, ROS control documentation, fit and pricing evidence. HOLD pending authentic instrument/support assets, mechanical datum and native fine-mode noise/export evidence. No integration or acquisition.

- **2026-12-18 · [R09 Trimble X12 High x10 qualification](release09/x12-qualification.md).** Licensed genuine Z+F 5016 OEM-family model discovered, manufacturer-confirmed relationship to X12, exact base axis and mount drawing, 90553 dual-clamp real support and drawing, current native mode/structured export route and charger. HOLD pending variant geometry, footprint and exact native-mode response. No acquisition.

- **2026-12-18 · [P40 extended mission power](release09/p40-extended-power.md)** and [inactive numeric source profile](release09/p40-extended-power.json). OEM GEB271/GKL271/GEV259/GEV225 precharged external kit, actual 7.5 h typical runtime / 3.5 h charge / six-hour cutoff, catalog capacity conflict, physical route/clearance and cost evidence. Dedicated GKL123 24V/7.5A direct mains supply with conditional industrial distribution and cable protection. No assumed site feeds, no new run.

- **2026-12-18 · [R10 high-reach industrial inspection hardware](release10/high-reach-hardware.md).** Real Güdel TMV freestanding 16 m lift versus 3 m traveling combination, KUKA KL4000/QUANTEC actual overhead pairing, gantry and lift alternatives, hangar height and sensor-cap analysis. All assemblies HOLD pending specific commercial supports, flange, power, validated model and calibration. No new acquisition.

- **2026-12-18 · [R10 rover auxiliary power qualification](release10/rover-power.md)** and [inactive sourced profile](release10/rover-power.json). Exact current AF:12.26 RB-KAIROS+ UR12e OEM catalogue establishes factory 24 V/VBATT outputs, 48 V/58 Ah pack and 11 h catalogue autonomy. OEM included dock specifies 1,200 W. Direct 24 V is conditional pending 5 A branch rating, connector/harness and regulation; actual charge and loaded runtime unresolved. MEAN WELL converter and Newcastle industrial mobile power investigated, Mech-Eye NANO-GL lower-power camera rejected for active design; no implementation or run.

- **2026-12-18 · [R11 P40 source arbitration and native window timing](release11/power-evidence.md).** OEM simultaneous and hot-swappable internal/external supplies, automatic internal A-to-B transfer and separate battery state display. External depleted-connected failover, priority and exact native window timing unverified. Existing 151-window four-batch distribution costs 695 s area-model / 3,285 s stripe-model (both current R11 factor 2) versus 609 s two-survey allowance. Separate one-survey case 3,855 s available before stages; no new acquisition or aggregate battery credit.

- **2026-12-18 · [R11 MR130 peak-power correction and continuous wrist profiler](release11/wrist-power.md)**, [inactive inputs](release11/wrist-power-evidence.json). OEM MR130 rev1.3 p.15 gives 100 (120) W peak in addition to 45 W stream/15 W idle; 48 W tool insufficient and factory 24 V base amps unknown. Gocator 2490 312490A-2-R-01-T physically real, 13 W, 1,920 samples × 370 Hz native full view, 0.35–1.875 m, 0.39–2.0 m scan width. UR+ software/hand-eye documented, specific stock 2490 mount and wrist power connector/voltage/safety qualification unavailable. Keep MR130 active, no new acquisition.

- **2026-12-18 · [Gocator 2490 mechanical and stock cable qualification](release11/gocator-2490-mount.md).** Factory 2490A mounting drawing and exact PL-AB11 STEP match four 40 × 263 mm centers, and an entirely catalogued modular ISO50/T-slot chain has nominal matching geometry. Master 810 + 301173/301165 high-flex cordset supports head power/sync/data at 15 W nominal. Complete installed power/harness, mechanical dynamic and tool-clearance evidence, return noise and synchronization still GAP. No replacement or new run.
- **2026-12-18 · [R11 continuous profiler motion and timestamp study](release11/gocator-motion.md)** and [measured-only pose anchoring and industrial fiducial candidates](release11/pose-anchoring.md). Actual archived UR12e encoder FK and S300 returns, native profiler pitch and area sensitivity, timestamp/pose uncertainty, stocked Calib.io board and Leica target, isolated visual factor API + synthetic observability test. Zero new acquisition, no score or physical readiness claim. Hardware/target assembly, measured survey, synchronized hand-eye and new calibrated data remain GAP.

- **2026-12-18 · [Industrial permanent fiducial candidates](release11/fiducial-products.md).** LSE 030-13702 kit of twenty screw/glue-mount 200 mm AprilTags (IDs60–79) and CALITAR CALI100030TAR.9/.10 ten/25 300 mm industrial boards (240 mm black square, numeric flatness/pattern tolerance, exact order options verified). CALITAR mounting remains conditional; actual anchor survey required. S300 reference SKU 1050193 is Expert with CMS reflector landmark mode, but installed revision/telegram and reflector safety unknown. Native RGB range and pose sensitivity documented. No active sensor slot, no new run.
- **2026-12-18 · [R11 fiducial placement and recorded path reach](release11/fiducial-placement.md).** Object-independent ten wall patches and empty-scene MuJoCo visibility, two useful launch wall target positions, 71 archived wrist exposures outside viable wall and existing fixture range; surveyed-corner pose conditioning, real mounting/measurement still GAP. No runtime pose or scene changes.

- **2026-12-18 · [R10 measured sensing evidence and R11 powered handoff](release11/sensor-evidence.md).** Whole-object stationary baseline and separately sealed conditional aperture contrasts; measured local density saturation, time-aware recommendation, actual 369-window schedule versus current R11 60/95 W external budget. No fresh R11 acquisition or unqualified narrow-mode endorsement.

- **2026-12-18 · [P40 1° native detail-window qualification](release11/p40-narrow-window-qualification.md).** OEM custom boundaries, scan-list acquisition, 0.8 mm/10 m fixed resolution, 3D SDK/polar export and E57 Data Copy license condition confirmed. No minimum aperture, accepted input increment, 1° native-grid receipt or physical slew/write time published. The 1° arm's +0.0079 pp remains conditional, not promoted; preserve current engineering configurations.

- **2026-12-18 · [External metrology localization qualification](release11/external-metrology.md).** Exact Leica AT960-XR 576862 + TMC30-B 576400 or factory wireless T-Probe automation frame 875900; 1.2–30 m 6DoF, sub-mm nominal sensitivity, independently confirmed commercial real-time interfaces and stock tracker stand/battery. API Radian Pro + SmartTrack longer 50 m prospect, factory AS1-XL/WRTL continuous scanning alternative. Conservative count requires removing two P40s for one tracker plus active target, three for opposing trackers plus target. Existing weak covariance is measured estimator output; no guaranteed coverage or complete real assembly. Mount/CAD, exact target power/sync and line-of-sight remain GAP, no new run.

- **2026-12-18 · [R12 continuation sensor forensic evidence and R13 recovery support](release13/sensor.md).** Exact native measurement verification, isolated registration experiments, measured overlap/conditioning recovery-view rank and no new sensor acquisition or score.

- **2026-12-18 · [R14 fixed power and perception-count decision](release14/fixed-power-decision.md).** Verified exhausted nominal R11 ledger, manufacturer typical runtime sensitivity, source transfer and grounded AC constraints, same-budget fresh native allocation alternative and conditional product-level R4 counting. No new hardware or mission activated.

- **2026-12-18 · [Three additional P40 positions, R14 pre-approval](release14/three-additional-p40.md).** Exact additive elevated and floor candidates screened against current measured map; each 18-head engineering assembly checked on the actual hangar using existing official MuJoCo fixtures and stock power-kit equivalents. No acquisition, score, active inventory or code change.
