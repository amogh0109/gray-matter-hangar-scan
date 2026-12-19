# Moving a rover scanner · Pre-approval rules review · 2026-12-18

**Whole-object coverage within 3 mm and 100 mm was not recalculated.** [Release 07](release07/README.md) remains the unchanged baseline. This is a rules and evidence review only. Neither configuration is approved for installation.

**Decision.** Both a motorized tilt stage and a six-axis arm may position a real scanner. A tilt changes pointing direction about its pivot, with little baseline change. An arm can relocate the optical center around an occluder. If a new perception head is essential, the conservative option is **15 fixed + 4 rover + 1 new = 20**. That departs from the existing 16-head plan and needs approval before any change. If retaining all 16 is essential, moving an existing sensor without duplication keeps 20, contingent on a supported mounting and continued navigation function. No verified retrofit is assumed.

## Authority and counting

The [organizer brief](https://gmr-hack-26.vercel.app/) and [FAQ](https://gmr-hack-26.vercel.app/ask-questions#faq) returned the unique-ID gate on 18 December. No sign-in, submission or contact. Used [the supplied 17 rules](../../RULES.md) and [saved organizer extraction, R4 and FAQ detail](../../CHALLENGE.md#seventeen-official-rules) dated 16 December. The integrated-component text is in the consolidated R4 entry. A live revision, specific SKU ruling or explicit encoder exemption could not be verified.

| Accounting basis | Existing | With one separately fitted 3D scanner |
|---|---:|---:|
| [Current project reservation](release07/sensors.json), 16 P40 + D435f + two S300 references + one inactive VN-100 reference | 20 | **21**, over |
| Treat unmodified factory Safety perception suite as one commercial product under R4 | 17 | **18**, conditional |
| Retain the four-device reservation and withdraw one complete fixed station | 19 | **20**, conservative |

The [Robotnik Safety sheet, p. 2](https://static.generation-robots.com/media/robotnik-datasheet-rb-kairos-en.pdf#page=2) and [manufacturer component list](https://robotnik.eu/products/mobile-manipulators/rb-kairos/) support factory inclusion of depth camera, IMU and safety LiDARs. Optional 3D LiDAR is listed separately. Count it individually even if ordered together. [Dealer family](https://www.generationrobots.com/en/404396-rb-kairos-indoor-autonomous-mobile-robot.html) and [saved variant evidence](gst-audit-2026-12-17/hardware-correction.md) identify Safety 404396-2075, A-000000-07969. Variant-specific URL could not be rechecked directly. Exact S300 and VN-100 versions remain GAP. A factory manipulator package needs its own inventory.

An arm or tilt motor is an actuator. Internal position encoders used for joint feedback are reasonably treated as built-in proprioception. Model their error, latency and offsets. Count additional standalone cameras, ranging devices and external trackers. Turning off an installed camera, alternating heads, sharing a controller or hiding a layer does not establish a free slot. Removing a safety device is not a counting strategy.

## Physical evidence · sources checked 18 December

- **Tilt example, one [FLIR PTU-5 445-0005-01-00](https://oem.flir.com/products/ptu-5/?model=445-0005-01-00).** In production, distributor/RFQ, integrated encoders, 2.2 kg top payload and 0.1° pointing accuracy. At 2 m that angle alone corresponds to about 3.49 mm transverse displacement, before pose and range errors. This is a sensitivity example, not a coverage forecast. Compare the [existing support and power study](motion.md). GAP for exact scanner, center of gravity, mounting, travel, cable path, power, articulated CAD and USD installed quote. No existing P40 head is assumed compatible.
- **Arm example, one [Robotnik RB-KAIROS+ UR7e](https://robotnik.eu/products/mobile-manipulators/rb-kairos/), [manufacturer inquiry](https://robotnik.eu/contact/).** Industrial metrology application, OEM DC arm, [six joints, 850 mm reach, maximum 7.5 kg](https://www.universal-robots.com/manuals/EN/HTML/SW10_12_1/Content/prod-usr-man/complianceUR7e/H_g5_sections/appendix_g5/tech_spec_data_7e.htm). This is an integrated product option. The Safety dealer SKU alone does not establish a compatible retrofit. GAP for exact ordering configuration, tool interface, wrist mass and moment, stability, loaded motion, CAD, charge cycle and USD quote. Price the complete package once if substituted. No custom adapter presumed.

## Rule checks for both alternatives

| Rules | Acceptance condition |
|---|---|
| 1–3 | Confirm exact commercial variants, industrial procurement and every support. Model real FOV, range, resolution, noise, reach, payload, joint ranges, speeds, accelerations and runtime/charge time. Include per-sensor datasheets. Account for shared power and waits. The existing rover's loaded acceleration and charge duration remain unverified. |
| 4–5 | Apply the inventory above. Platform combinations are allowed. No arm is mandatory. |
| 6–7 | Retain the same local and hosted simulation pipeline. Only physics may consume uploaded geometry for sensing and contacts. No object-derived path, samples or hole filling. Keep independent scoring outside the pipeline. |
| 8–10 | Estimate the sensor pose from noisy base localization, timed encoder measurements and calibrated transforms. Register and merge measured returns autonomously. At rest include settling and residual error. If scanning during motion, model acquisition timing and compensate motion from estimates. No manual aiming or true pose stitching. |
| 11–12 | Move the sensor only. Do not shift or flip the object. Preserve reviewable source and provenance, no participant code sharing. |
| 13–15 | Update the priced BOM, mounting, power and premium Notes, system write-up and configuration. AI and services are permitted. No publication needed for this decision. |
| 16–17 | Show recognizable hardware, moving joints, planned and actual mobile paths, sensor trajectory, live recording FOV and markers. Check the full swept assembly against hangar, object and other hardware. Show collisions in 3D and log time and parts. Document intended contacts. |

**Floor and display.** The saved rules specify no exemption for hidden floor-adjacent object surfaces. A clearly labeled, reversible display filter may suppress clutter in an auxiliary view. Keep a full inspection view, genuine gaps, recorded returns, contact overlays and logs intact. Never mask a collision or represent missed surface as scanned. Hangar floor does not earn coverage. Removing display points cannot change the submitted PLY, denominator or scores. Any real output filter must operate on measured data and known hangar geometry and be evaluated on the resulting whole-object PLY.

**Fair comparison if approved later.** Preserve release 07. For the conservative new-head option compare 15 fixed plus the unchanged rover, the identical new scanner rigidly mounted, then tilt versus arm with that scanner, using the same supported technology, autonomous policy constraints, native settings, noise assumptions, time accounting and independent sample protocol. Keep the original 16-head result visible separately. Do not attribute a simultaneous change of head, base, station count or exposure budget solely to actuation. Report whole-object 3 mm and 100 mm, elapsed acquisition, error, collisions and cost. No score feedback for placement.
