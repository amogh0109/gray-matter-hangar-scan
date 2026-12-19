# Safety 787 · 17-rule evidence matrix · 17 December 2026

**Whole-object coverage was 90.3092% within 3 mm and 99.9276% within 100 mm** on the same [release 01 merged output][summary], job `92aec56cda84e4d6a1c0fa33`. The [independent local assessment][score] used 1,000,000 surface samples, seed 42. Fixed alone reached 90.2338% and 99.8960%, so mobile added **0.0754 and 0.0316 percentage points** respectively. Both user targets passed. The [saved brief and FAQ][rules] define 3 mm for scoring. Only the organizers can award a contest result. [Repeat checks][repeat] evaluated the same output. Later releases have [bounded tests][split] and [replay checks][motion]. They have no new 787 coverage result here.

**Decision.** Preserve the result as engineering evidence. Resolve physical model gaps in R1–3 and R16 before claiming full fidelity. R6 and R12 require separate delivery steps. “Shown” covers this run and the linked tests only. The [17 rules][list] and [project procurement policy][policy] have different scopes.

| Rule | Status | Direct evidence and next action |
|---|---|---|
| 1 · Real products | Partial | [Sourced equipment][cost] includes ex-demo Leica P40 827494, GST120-9 + GST4 + GDF323, Robotnik RB-KAIROS Safety A-000000-07969 and D435f. [Factory sheet][factory] establishes two safety scanners and VectorNav family. Confirm the modeled S300 Expert 1050193 pair, VN-100 Rugged and installed offsets before claiming an exact factory build. |
| 2 · Real specifications | Partial | [Instrument][instrument] uses 360° × 290°, 120 m Normal, native 80,555 per turn. [Leica evidence][p40] supports pitch and timing. Obtain raster metadata for 32,446 assumed rows and seam phase. Validate range noise at modeled 10% reflectance versus 78% precision reference and finite-beam edge response. [D435f][fusion] uses 1280 × 720 at 64 views. [Bench comparison][camera] flags excess temporal scatter and low fill. Experimental v3 remains separate. Check S300 error outside its cited 2 m test range and drive limits below. |
| 3 · Batteries | Partial | [Leica schedule][energy] gives two GEB242 per head, typical 5.5 h operation, GKL341 four slots with two priority channels, 4 h allowance per pair. Sixteen chargers can restore 32 packs in parallel under adequate mains. [Later trace audit][hold] holds on unknowns, including rover charge time. No automatic refill inferred. |
| 4 · Sensor cap | Shown | [Inventory][inventory] is 16 P40 + one D435f + two navigation lidar + one mounted, inactive IMU = 20 even when counted separately. Integrated-product convention gives 17. No extra cameras for stereo or display. S10 absent. |
| 5 · Platform | Shown | [Run][run] and [rover][mobile] use fixed stations and one omnidirectional base. No arm or drone fitted or required. |
| 6 · Simulator | Partial | [Local release][local] runs MuJoCo, Warp sensor queries and Pygame. [Live frames][http] and [download hashes][checks] document local service. Deliver reviewer website and GitHub reproduction below. |
| 7 · Measured points | Shown | [Data boundary][boundary], [planner input][planner] and [lineage checks][checks] separate object physics from registration, proposal and fusion. Online controller shares a process with physics. Code and replay checks establish the tested data flow. |
| 8 · Estimated poses | Shown | [Hangar-plane fit][reg], [route decisions][mobile] and [fusion][fusion] use measured ranges, wheel odometry and measured-cloud alignment. True transforms serve physics and display. |
| 9 · Registration | Shown | [Bundle check][checks] verifies 698,731,121 fixed + 3,047,118 retained mobile = 701,778,239 measured points in one world-frame PLY. |
| 10 · Autonomous | Shown | [Upload][request] through [52-stop proposal][proposal], [63 decisions and retry search][motion] and [download][checks] completed without resumed stages or manual steering. Unseen objects remain untested by judges. |
| 11 · No object contact | Shown | [Sweep][sweep] checks 304,740 intervals. No object contact, no manipulation. [48 planned seats][seat] are support contacts. |
| 12 · Code review | Delivery open | [Manifest][manifest] and [source boundary][boundary] support local review. Supply full reviewable source privately to judges via GitHub. Participant code sharing prohibited. |
| 13 · Cost | Local PDF ready | [Revision 2 PDF][pdf] pp. 1–2 and [ledger][ledger] give sourced hardware, supports, bundled items and premium Notes. USD 580,784.25 scenario estimate uses mixed tax bases and FX. Update if hardware changes. |
| 14 · AI | Permission | [R14][list] allows assistants. No mandatory tool or subscription. |
| 15 · Services | Permission | [R15][list] allows open-source libraries and hosting. [Pinned dependencies][pins] document local choices. |
| 16 · Visualization | Partial | [Fixed guide][fixed], [rover][rover], [replay][replay] and [viewer][viewer] show product models, wheel motion, path lines and FOV guides. Verify mounts and cases against final SKU, planned and actual lines, and FOV during recording on the delivery build. No fiducials installed. |
| 17 · Collisions | Shown in tested scope | [Run log][run], [mobile sweep][sweep] and separate [nine-contact stop][negative] document detection, time, parts and consequences. [3D contact example][contact] is a different test. Retest visualization and stops after any geometry change. |

### Smallest missing evidence

- **Drive.** Applicable manufacturer-supplied numeric limits are a defensible R2 basis when tied to the exact SKU, firmware, payload and operating mode, enforced in simulation and checked against motion traces. Include signed translation, braking, yaw and driven-wheel rates and accelerations. The rules prescribe behavior without a particular certificate. [Robotnik's simulation profile][control] uses 110 mm radius versus 127 mm in the [reference model][geometry], with different track and wheelbase. Its −3/+1.5 m/s² planar limits and our 0.20 m/s² commands cannot establish actual Safety limits.
- **Energy and time.** Obtain the matching 48 V 58 Ah pack and dock specifications for runtime under a stated duty and charge duration between defined states of charge. The 12 h ceiling and ideal 2.32 h energy quotient alone are insufficient. [Energy validation][runtime] applies additional project controls. A loaded charge curve, a purchase of 16 units, physical commissioning and a manufacturer control API are not stipulated by the [simulation rules][rules]. Physical concurrency, battery health and unattended transfer still need verification for deployment. Assuming concurrent fixed scans then driving, 3,246 + 1,523.7 = **4,769.7 simulated seconds** before overhead. Full coverage was not reached. Time to full remains unknown. The 801.218 s worker time is separate.

### Delivery checklist from the [saved submission form][rules]

1. **D1, D2, D6** · Submit the [same PDF][pdf] with Notes and final-page architecture, strategy, localization, registration and contact write-up. Upload PDF ≤10 MB or link it in the repository.
2. **D3, D4** · GitHub must include full runnable source, local instructions through stitched PLY, and each sensor's FOV, range, resolution, noise and datasheet URL. Include [hardware-evidence.json][hardware] beside [safety-sensors-v2.json][sensors]. All three checked portable snapshots omit that target of four sensor pointers and one controller pointer. Add explicit active noise model references, mark IMU measurement disabled and optical fields inapplicable. Recheck a clean checkout.
3. **D5** · Keep a functional reviewer link live **120 h after submission**. Judge uploads arbitrary STL and retrieves a stitched PLY. Offer background completion report by download or email, or live fast-forward. Include R16–17 displays. The [local dashboard][home] and [deployment controls][deploy] support testing. A separate monitoring dashboard and video are optional. Five judge tests use the link and five run from GitHub.
4. **Form** · Within 48 h of first sign-in supply repository URL, website URL, BOM, full name and email. Check submission, review, then send and retain the ID. Optional video ≤20 MB MP4/MOV/WebM or external link. No account, publication, submission or uptime verification performed.

### Verification scope

[Receipt checks][receipt] matched the five bound records. Request, summary and manifest references agreed. The 8,421,339,011-byte merged file matched recorded size and saved HTTP digest agreed with summary. No new payload hash, scoring or acquisition. All 15 workspace dependency pins matched. Checked 93/94 release 01, 115/116 release 04a and 118/119 [release 05 manifest][latest] files, excluding the sample object STL in each. All checked hashes matched. At 05:09 ET D had 28,049,305,600 bytes free and F had 14,460,620,800. F was 444,959,232 bytes short for [physical split output][split]. The newer [release 05 stream preflight][health] passed the disk thresholds of 26,552,368,960 on D and 5,905,757,072 on F by serving a verified merged PLY from existing bytes. Its [placement test][place] stopped on nine contacts. Energy remained on hold. Recheck before a new acquisition.

[score]: ../../../analysis/reports/20261217-787-safety.md
[repeat]: ../../../analysis/reports/20261217-safety-replication-noise.md
[camera]: ../../../analysis/reports/20261217-d435f-variance-v3.md
[rules]: ../../../CHALLENGE.md
[policy]: ../../../AGENTS.md
[list]: ../../../RULES.md
[cost]: hardware-correction.md
[geometry]: commissioning-v2.md
[factory]: https://static.generation-robots.com/media/robotnik-datasheet-rb-kairos-en.pdf#page=2
[p40]: ../p40-safety-2026-12-17/p40-control.json
[energy]: ../p40-safety-2026-12-17/README.md
[hold]: F:/GrayMatter-runs/mobile-energy/safety-92aec56c.json
[sweep]: F:/GrayMatter-runs/mobile-sweep/release01-sweep-92aec56c.json
[control]: https://github.com/RobotnikAutomation/robotnik_simulation/blob/8273bc97470c6c4ec532b4223f0af0e0ab18e644/robotnik_gazebo_ignition/config/profile/rbkairos/rbkairos_ros2_control.yaml
[hardware]: hardware-evidence.json
[receipt]: ../p40-safety-2026-12-17/receipt-92aec56c.json
[sensors]: safety-sensors-v2.json
[local]: ../../../rebuild/portable/RELEASE-2026-12-17.md
[split]: ../../../rebuild/portable/SPLIT-2026-12-17.md
[deploy]: ../../../rebuild/portable/DEPLOYMENT.md
[runtime]: ../../../rebuild/energy_notes.md
[boundary]: ../../../rebuild/portable/BOUNDARY.md
[manifest]: F:/GrayMatter-runs/solution-lab-portable/release01/files.json
[reg]: F:/GrayMatter-runs/solution-lab-portable/release01/rebuild/engine_registration.py
[viewer]: F:/GrayMatter-runs/solution-lab-portable/release01/rebuild/viewer.js
[pins]: ../../../rebuild/requirements.txt
[negative]: F:/GrayMatter-runs/solution-lab-portable/release04a-split-smoke/run.json
[pdf]: ../../../output/pdf/gray-matter-gst-bom-2026-12-17-v2.pdf
[ledger]: cost-ledger-v2.json
[summary]: F:/GrayMatter-runs/solution-lab-portable/release01/.rebuild-runs/92aec56cda84e4d6a1c0fa33/summary.json
[instrument]: F:/GrayMatter-runs/solution-lab-portable/release01/.rebuild-runs/92aec56cda84e4d6a1c0fa33/instrument.json
[inventory]: F:/GrayMatter-runs/solution-lab-portable/release01/.rebuild-runs/92aec56cda84e4d6a1c0fa33/safety-sensors.json
[run]: F:/GrayMatter-runs/solution-lab-portable/release01/.rebuild-runs/92aec56cda84e4d6a1c0fa33/run.json
[fusion]: F:/GrayMatter-runs/solution-lab-portable/release01/.rebuild-runs/92aec56cda84e4d6a1c0fa33/fusion.json
[mobile]: F:/GrayMatter-runs/solution-lab-portable/release01/.rebuild-runs/92aec56cda84e4d6a1c0fa33/mobile.json
[http]: F:/GrayMatter-runs/solution-lab-portable/release01/.rebuild-runs/92aec56cda84e4d6a1c0fa33/http-check.json
[planner]: F:/GrayMatter-runs/solution-lab-portable/release01/.rebuild-runs/92aec56cda84e4d6a1c0fa33/planner/run.json
[checks]: F:/GrayMatter-runs/solution-lab-portable/release01/.rebuild-runs/92aec56cda84e4d6a1c0fa33/bundle-check.json
[request]: F:/GrayMatter-runs/solution-lab-portable/release01/.rebuild-runs/92aec56cda84e4d6a1c0fa33/request.json
[proposal]: F:/GrayMatter-runs/solution-lab-portable/release01/.rebuild-runs/92aec56cda84e4d6a1c0fa33/proposal.json
[seat]: F:/GrayMatter-runs/solution-lab-portable/release01/.rebuild-runs/92aec56cda84e4d6a1c0fa33/physics-seating.json
[fixed]: F:/GrayMatter-runs/solution-lab-portable/release01-S01.png
[rover]: F:/GrayMatter-runs/solution-lab-portable/release01-rover.png
[replay]: F:/GrayMatter-runs/solution-lab-portable/release01-replay.png
[contact]: F:/GrayMatter-runs/solution-lab-portable/release01-contact.png
[home]: F:/GrayMatter-runs/solution-lab-portable/release01-home.png
[motion]: F:/GrayMatter-runs/solution-lab-portable/release05-motion-check.log
[latest]: F:/GrayMatter-runs/solution-lab-portable/release05/files.json
[health]: F:/GrayMatter-runs/solution-lab-portable/release05-health.log
[place]: F:/GrayMatter-runs/solution-lab-portable/release05-placement.log
