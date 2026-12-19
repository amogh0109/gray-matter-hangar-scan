# Release 07 · Effective Safety sensor configuration and rule addendum

17 December 2026 · **Whole-object coverage reached 90.3073% within 3 mm and 99.9325% within 100 mm.** The independent local pair used one million identical surface samples, seed 42. Fixed alone reached 90.2338% and 99.8960%. The rover added 735 and 365 hits (+0.0735 and +0.0365 percentage points). Accepted point-to-surface RMS increased from 1.459 to 2.494 mm. Both user targets passed on one merged output. Full coverage was not reached. These figures belong only to release 07.

## Which values applied

Use [sensors.json](sensors.json) as the release-specific R2/D3 inventory alongside the frozen package. It records the executed settings, manufacturer references, overrides, uncertainties and SHA-256 bindings. The simulator does not read this post-run record. All sensor URLs were taken from the archived product evidence dated 17 December 2026. Local checks verify their provenance and syntax without claiming current internet reachability.

| Installed or represented product | Executed configuration | Remaining uncertainty |
|---|---|---|
| 16 [Leica P40](../p40-used.json) on [GST supports](../trial-p40-gst.json) | S01–09, S11–17 upright, 360° × 290° instrument coverage, 0.4–120 m, 80,555 × 32,446 sites/head at stride 1. [Native code](../../../rebuild/native_sensor.py) applies Gaussian angle and range scatter, correlated head bias and scale and 2% assumed loss. | The [mode adapter](../../../rebuild/p40_trial.py) infers elevation rows and seam. The beam uses a center ray. Precision references at 78% albedo do not validate assumed 10% reflectance, edge mixing or simultaneous operation. |
| One RealSense D435f 82635D435FDK | [Envelope v1](../../../rebuild/depth-envelope-v1.json) overrides [legacy defaults](../../../rebuild/mobile_config.json) and [v2 offer](../gst-audit-2026-12-17/safety-sensors-v2.json). **0.280–3.000 m optical Z**, 87° × 58°, all 1280 × 720 pixels once at each of 67 settled views. The [sensor](../../../rebuild/mobile_scan_envelope.py) gates geometric Z, checks both eyes and projector, preserves raw Z16 tails. [Fusion](../../../rebuild/mobile_scan.py) gates measured values inclusively at 280–3000 mm. | The legacy 300 mm lower bound, 3 mm sigma floor and 3% loss are inactive. The v1 2% parameter is an aggregate scale at 2 m. The simulation combines persistent pixel and unit terms with frame gain, 0.14 px disparity scatter, 1/32 px disparity and 1 mm depth quantization. Conditional loss is 0.9397% through 2 m, multiplied by (Z/2 m)² thereafter. Visibility losses are separate. Controlled target data do not guarantee field performance. |
| Two SICK S300 Expert reference 1050193 | [Navigation](../../../rebuild/mobile_physics.py) uses 541 samples across 270° at 0.5°, 10 Hz, 0.05–8 m. Measured mask ±120°. Assumed Gaussian 30 mm sigma and 2% loss. | CMS uncertainty beyond cited 2 m lacks validation. The warning field does not establish protective stopping performance. |
| One VectorNav VN-100 Rugged reference | Mounted [geometry](../../../rebuild/mobile_rig.py) only. No inertial observations. Optical and measurement fields are null. | Exact delivered IMU and S300 revisions remain open. |

The [Safety rover](../../../rebuild/mobile_profiles.py) uses a D435 reference transform with a D435f filter overlay. The 14.9 mm casing offset and modeled housing overlap need reconciliation with the 4.7 mm glass reference. Verify actual mounts. The 100 kg payload and 1.5 m/s maximum are catalogue values. **safety-ramp-v1** reduced the 0.35 m/s nominal setting to 0.299757 m/s and capped command acceleration at 0.178295 m/s², yaw rate at 0.32 rad/s and yaw acceleration at 0.343901 rad/s². Measured simulation peaks passed the programmed limits. [Vendor ROS simulation limits](../gst-audit-2026-12-17/hardware-evidence.json) use 110 mm wheel radius versus the modeled 127 mm. Exact loaded hardware acceleration and braking remain unverified.

## 17-rule update

[Saved rules](../../../RULES.md) and [FAQ, scoring and deliverables](../../../CHALLENGE.md) govern the assessment. This supplement leaves the earlier matrix intact.

| Rules | Evidence in this build | Still open |
|---|---|---|
| 1–3 | Named commercial products, active sensor settings, [P40 energy schedule](../p40-safety-2026-12-17/p40-energy.json) and [robot pack data](../../../rebuild/energy_config.json). The accounting model debits 3,246 s concurrent fixed acquisition, 265.81 s known powered delay and 1,777.4 s drive. No charging credit. | Equipment and response limits above. The 48 V 58 Ah pack's 12 h upper bound lacks matched duty and charge duration. Energy remains HOLD_UNVERIFIED. The 5,289.21 s debit includes host work and cannot be reported as time to full scan. |
| 4–5 | 16 + 1 + 2 + 1 = 20 even counting bundled devices separately. Fixed plus rover allowed. No S10, arm or drone. | No spare device under this conservative count. |
| 6, 12 | The [private service](../../../rebuild/private_service.py) completed a local run. The clean build passed 83 bounded tests. Release 07 restores the companion file for all five evidence pointers missing from earlier packages. | Authorized GitHub delivery and judging link, STL upload through stitched PLY, 120 h availability after submission and code review remain separate. Include this supplement in future packaging. |
| 7–10 | Original [planner handoff](../../../rebuild/planning_gate.py) used measured PLY and restricted metadata. Both handoff and proposal hashes checked. Wall fit and wheel odometry, 52 goals reached, 66 route decisions and 67 depth views. Existing verification reconstructed 698,731,121 fixed and 3,515,229 mobile measurements and checked all 702,246,350 merged rows in order. | Evidence covers this run. Tangential launch position relies on the nominal prior. Do not infer generalization or organizer certification. |
| 11, 17 | No object contact or hull stop recorded. 48 support seats, 355,480 checked 5 ms intervals, 355,481 trace rows. [Sweep implementation](../../../rebuild/mobile_sweep.py). | No collision occurred to display on this aircraft. Keep the separate positive collision test and display checks for delivery. |
| 13–15 | [BOM v2](../../../output/pdf/gray-matter-gst-bom-2026-12-17-v2.pdf) retains the same devices, Notes and write-up. USD 580,784.25 estimate. AI and libraries allowed. | Installed cost unknown. No new hardware cost from this settings overlay. |
| 16 | [Viewer](../../../rebuild/viewer.js), [desktop](../../../rebuild/desktop.py), vendor models and 8,903 decoded display frames. No fiducials. | Confirm visual mount fidelity, wheel motion, planned and actual trajectories and visible FOV while recording on the delivery build. |

**Storage correction.** Streaming served one verified 8,426,956,343-byte PLY without another physical merged copy. At 05:50 ET the primary volume had 13,022,453,760 bytes free against 26,552,368,960 required for a repeat. The secondary had 14,265,057,280 against 5,905,757,072. The system volume had 2,306,543,616 against 2,147,483,648. The primary therefore blocked another full run. Recheck admission without bypassing reserves.

## Bounded verification

Run [verify.py](verify.py) with Python 3.11 from this folder. Supply the two local directory arguments privately.

```powershell
python -B verify.py $releaseRoot $resultDirectory
```

The first directory contains the release 07 files.json. The second holds summary.json and request.json. The checker reads only small metadata and source files, validates all 17 selected source digests, resolves the five evidence pointers, and compares the effective configuration against the seven bound records and summary. Payload hashes are recorded values. No point cloud or object model is opened. Source paths in the JSON are relative to the release root, and record names are relative to the result directory. The 15 dependency pins matched. The actual selector reproduced the active and legacy camera gates. Separate mutations to 300 mm and verified hardware limits both failed as expected.

| Artifact | SHA-256 |
|---|---|
| Effective sensors.json | `73d8ad29f18b755f99fc64bef217740fef7b037dae05d0d68b3cc2a2e2a5e7f8` |
| Original source archive | `49443a2b5afaa6340df93ef3ec99f769f499e4bfa67c1b96566b480300b34ff7` |
| Original files.json | `d339b6d8471b9e173d99aaf11de22739a61b9ced3239ef980d5598c0fb33ff47` |
| Active depth-envelope-v1.json | `b530c265e1cfc058e5737789d575d1470538014185d446828990506166d7143e` |
| Original summary.json | `e5eb2e9299ffb78686cd8d2ca072861e060881357b21ecf398036e5d07c00928` |
| Merged PLY, reported by export and pair | `25036ab6c24f10b2f810d922fc0c8cfca6aee1202590b0f0128e6e0b83ec5405` |
| Independent paired assessment, identical embedded summary | `ec678ee52df4fda12a7d70a87a9240e597a6a5f6b19101a8da159541e142b92a` |
| Full reconstruction log | `cf376c29f950920cc09ec7d28ad16541109e8388fc4a96548b57de4520709471` |
| Stream export log | `9549f207293c6509c427aca2697ead540824da7e0cabc585d956e841e1978f16` |
