# Current checklist update — 18 December 2026

> Current reviewer update: [Final reviewer guide and verification status](RUN-AND-EVIDENCE.md) and [effective sensor evidence index](sensor-config.json). The earlier planning checklist below is retained for chronology. Open hardware evidence gaps are explicitly labeled **NOT VERIFIED**; other open requirements are described directly.


See [price evidence and remaining technical gaps](PRICE-AND-RELEASE-NOTE.md), [revised three-page BOM](Gray-Matter-BOM.pdf) and [current delivery status](DELIVERY-STATUS.md). The public source and judge website have been delivered, but the new uploaded job has not completed its stitched PLY. The independently assessed best staged aggregate does not establish the fresh autonomous condition. Full installed pricing remains unknown despite a $621,987 sourced planning subtotal.

The original freeze checklist follows, with its historical prepublication statuses.
# Submission checklist

**Final freeze:** the existing source and hardware are frozen by Amogh's decision. Statuses reflect local inspection on 2026-12-18, including the [final R15 assessment](FINAL-RUN-RECEIPT.md). OPEN is unresolved; PARTIAL means there is supporting evidence but acceptance has not been established. Mandatory delivery gaps remain disclosed in the final package.

## Required deliverables

| Item | Format / reviewer acceptance | Current state |
| --- | --- | --- |
| D1 Hardware BOM | One PDF, at most 10 MB if uploaded. Include make/model, qty, unit and extended USD estimate, price source and basis, every robot/platform/sensor and added installation/structure, subtotal/total, assumptions and inclusions. | PARTIAL. Candidate draft, an incomplete installed total, several RFQs and missing integration hardware. |
| D2 Premium hardware rationale | In the Notes column of that same BOM PDF, cost relative to benefit for each premium item. | PARTIAL. Draft notes provided; final hardware/price reconciliation needed. |
| D3 Sensor configuration | Machine-readable config checked into submitted GitHub. For each sensor, actual FOV, range, native resolution, noise and manufacturer datasheet URL. Include model/SKU/count, effective overrides and limitations. | PARTIAL. P40, MR130 and base reference data distributed across files. Delivered base submodels and inactive reference sensor values remain gaps. |
| D4 GitHub | Full runnable source and exact clean-install/run instructions, including assets/dependency versions and an arbitrary STL to stitched object PLY. Reviewer access. | OPEN. Local hash-verified source archive prepared. No reviewer GitHub repository or clean-independent fresh execution. Existing portable example predates active configuration. |
| D5 Shareable simulation website | Upload arbitrary STL, automated simulation and downloadable stitched `.ply`; either background with email/downloadable completion report, or live with fast-forward. Runs for 120 h after submission. Real product visualization and collisions per R16/R17. | OPEN. Local development/replay routes exist; no external URL, matching hosted candidate or clean reviewer upload/download verified. |
| D6 Architecture and methods | Short write-up at the end of the BOM PDF, including scan strategy, pose estimation, registration/merging, hardware rationale and intended touching parts if applicable. | PARTIAL. Draft appended; align to final executable. |

The organizer tests five unpublished objects through the link and five from GitHub. A recorded replay or sample-specific cloud alone does not satisfy either interface. An optional video is MP4/MOV/WebM up to 20 MB for upload, or a cloud video link. No mandatory separate video, individual scans or pre-submitted sample PLY is listed; the simulation and code must actually produce one stitched PLY per test. Logs and collision display are required behavior. Bundling a small representative run manifest and replay instructions is useful supporting evidence.

## Rule and FAQ acceptance

| Rule | State | Evidence / acceptance still needed |
| --- | --- | --- |
| 1 Real hardware | PARTIAL | Confirm exact delivered variants, industrial procurement eligibility, all supports and accessories; distinguish industrial project requirement from organizer commercial minimum. |
| 2 Real specifications | PARTIAL | Effective native configuration, all sensor noise/FOV/range/resolution, robot reach/payload/joint limits/speeds/accelerations, conservative tolerances; resolve source-supported window timing, calibration, base sensor and acceleration gaps. |
| 3 Battery and charging | PARTIAL | Log realistic endurance, charge duration and elapsed power for all battery hardware. P40 external ledger exists; actual loaded rover runtime, charge, MR130 supply and capacity/duty remain unresolved. |
| 4 <=20 products | PARTIAL | Candidate conservatively has 15+4+1=20. Verify ordered configuration; exclude S02/S10 and all optional devices for selected layout. Passive fiducials do not count. |
| 5 Allowed platform types | SATISFIED IN DESIGN | Fixed scanners and mobile industrial arm are permitted. |
| 6 Full local + linked simulation | OPEN | Freeze and run matching fresh release via separate clean checkout and accessible website. Use official MuJoCo; Pygame and browser use same acquisition/planning code. |
| 7 No STL shortcuts | PARTIAL / CRITICAL | Review actual import/runtime data boundaries for every test path. Scene may load object STL only to generate scene, measurements and collisions. Planner, registration, cloud and targeting receive measurement data/estimated poses only; no ground-truth maps/files. Require provenance for every output row. Violation disqualifies. |
| 8 No true pose | PARTIAL / CRITICAL | Audit noisy sensor/odometry/encoder/registration chain, fixed and moving transforms, uncertainty and accepted/rejected scans; isolate simulator truth from pipeline. |
| 9 Application stitches scans | PARTIAL | Verify final merged PLY in one frame and complete digest with actual fixed + accepted mobile measurements. |
| 10 Autonomous upload → output | OPEN | Fresh unknown-object upload including search and autonomous finish, no per-object tuning, restarts, operator control or archival state. R11 was interrupted; final R15 is a sealed continuation including separate calibrated restarts, with all five final exposures rejected. It does not demonstrate the required fresh end-to-end workflow. |
| 11 Object static / collisions | PARTIAL | No planned object contact in candidate. Confirm object stays fixed, any contact is detected/displayed/logged; do not use contact to move/flip. FAQ permits declared intended contact. |
| 12 Full codebase / review | OPEN | Submit reviewer-accessible complete source including real runtime assets and licenses; no participant sharing. |
| 13 Priced hardware | PARTIAL | Complete D1/D2; sources and notes for each price, including all supports and integration hardware. |
| 14 AI permitted | SATISFIED IN DESIGN | Tools permitted, organizer pays no credits. |
| 15 Open-source/services permitted | SATISFIED IN DESIGN | Verify distribution rights separately. |
| 16 Real product visualization | PARTIAL | Verify every active product model and actual movement, arm joints, wheel paths, planned/executed path lines, active sensor FOV, fixed mounts and any fiducials. P40/power fixture equivalents have dimensional assumptions; ensure they meet recognizable shape requirement. Low rendering FPS permitted, timing remains physical. |
| 17 Detect/show/log collisions | PARTIAL | For every contact of system parts with object/hangar/other robots, use time and touching part names in run log and show contact visually. Include intended fixture seating separately. Exercise a negative collision fixture and complete normal run; include full swept-body and cables/attachments limitations. Zero logged events in bounded trials is not exhaustive proof. |

## Final delivery order

1. [ ] Record organizer account deadline (48 h from first sign-in), correct contact name and email, and destination URLs. Use the [submission form](https://gmr-hack-26.vercel.app/submit) and saved [FAQ/brief](../CHALLENGE.md).
2. [ ] Freeze candidate release; assign immutable commit ID. Reconcile all 17 rules and BOM/configuration/product mesh IDs with that exact commit. Update draft PDF with complete sourced estimates. Verify it opens, write-up appears last, and size <=10 MB.
3. [ ] Populate clean local source package using [REPRODUCTION.md](REPRODUCTION.md), with licensed assets, dependency locks, install commands and runtime configs. Independently clean-install and exercise an authorized fresh non-sample STL through local and hosted entry points. Dry runs and recorded continuations alone are insufficient.
4. [ ] Authorize GitHub destination and reviewer access; verify repository can be cloned by reviewer without private developer filesystem dependencies. Authorize service deployment destination/access/cost; verify link from independent reviewer context and stability/download/report/runtime/visualization. Preserve 120 h after submission, with uptime/storage/GPU/queue monitoring and sufficient reviewer output retention.
5. [ ] Confirm run result includes `merged.ply`, native measurement/estimated-pose lineage, report, time, collision logs, all visualization requirements and replay instructions for that run. Record hashes and distinguish simulated acquisition time from postprocessing and wall clock.
6. [ ] Fill required GitHub repository URL, simulation website URL, BOM PDF (upload or repository PDF link), full name and email. Optional video, personal site, LinkedIn/X/GitHub profile, resume (PDF <=5 MB; omit if already supplied). Review uploaded BOM and URLs. Select **Check submission**, inspect review including checklist, then obtain Amogh's explicit approval for **Send submission**. Save the submission ID shown by page/email, timestamp and exact delivered artifact hashes. Do not shut the service down until 120 hours after actual submission.

## Current project target vs scoring

Official scoring: 30 coverage (whole-object surface within 3 mm), 25 creative hardware, 20 simulated scan time, 10 output quality, 15 presentation. Points beyond 100 mm are excluded from judge error accounting; 100 mm coverage is not the 3 mm criterion. The project target of >=99.7% within 3 mm, intermediate >99.6% and >99.8% within 100 mm in the same qualifying fresh run is separate. No official grading formula for time or collision penalty is published. Report measured evidence without inventing a composite score or treating a guard/partial scan as time to full coverage.
