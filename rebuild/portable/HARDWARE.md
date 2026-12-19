# Hardware annex · release 07 · 17 December 2026

Use [Safety sensors v2](../../research/industrial/gst-audit-2026-12-17/safety-sensors-v2.json) with the adjacent [hardware evidence](../../research/industrial/gst-audit-2026-12-17/hardware-evidence.json). Resolve the four trace fields and controller limits relative to that JSON directory using JSON Pointer after the fragment delimiter. The P40 profile_path starts at the repository root. These evidence files have no authority over live measurements. The private service uses the Safety camera selection from [service jobs](../service_jobs.py) and [runner](../runner.py).

| Product and quantity | Measurement model and local sources | Limits |
|---|---|---|
| 16 Leica ScanStation P40, S01–S09 and S11–S17 | [Instrument profile](../../research/industrial/p40-used.json), [native acquisition](../native_sensor.py), [GST layout](../../research/industrial/trial-p40-gst.json). 360° × 290° instrument, 0.4–120 m software range, 80,555 × 32,446 logical grid. Per-axis 8 arcsec. Correlated 1.2 mm plus 10 ppm range term, scatter 0.4/0.5 mm at 10/50 m, 2% dropout assumption. | Row count, seam phase and material response uncertain. Layout overrides kit support with GST120-9 667301, GST4 332200 and GDF323 777970. No S10. |
| 1 RealSense D435f, legacy settings | [Safety variant](../mobile_scan_sensor.py) and [shared defaults](../mobile_config.json), sensor 0. Full 1280 × 720 at settled poses, 87° × 58°, 0.3–3 m. Depth sigma max of 3 mm or 2% of depth with correlated terms, 3% dropout, direct projector visibility under assumed low ambient IR. | These are simulation assumptions. The 2 m vendor test conditions do not establish the installed 3 m response. D435 in the base Xacro describes the geometry reference. The active Safety overlay adds the 0.5 mm filter. Verify extrinsics and depth response. |
| 2 SICK S300 Expert reference 1050193 | [Shared parameters](../mobile_config.json), sensor 1, and [measurement code](../mobile_physics.py). 541 directions, 0.5° pitch, 270° acquisition and 240° navigation, 0.05–8 m. Simulation uses 30 mm sigma and 2% dropout. | Exact supplied lidar revision, connector and mounted response unknown. No protective field certification. |
| 1 VectorNav VN-100 Rugged reference | [Mounted model](../mobile_rig.py) and [configuration](../mobile_config.json), sensor 2. No measurements. Optical FOV, depth range, pixel resolution and depth noise are inapplicable. | Exact installed revision unverified. Counted toward the total of 20. |

### Alternate depth model for the same camera

The optional [D435f envelope v1](../depth-envelope-v1.json) is an effective configuration overlay on the same physical article in the v2 annex. Its digest in fusion.json covers the exact JSON bytes here. The [model](../mobile_scan_envelope.py) uses the March 2026 D400 datasheet linked under datasheet_url in the [camera configuration](../depth-envelope-v1.json) as a reference for a controlled engineering hypothesis. One full 1280 × 720 exposure per settled view, 0.28–3 m geometric interval, direct stereo and projector visibility, 1 mm quantization and raw tails preserved. Cloud processing gates on measured depth. Conditional stochastic loss is 0.9397% through 2 m and increases quadratically beyond that. Its binomial margin assumes 589,824 eligible sites on a fully visible target. Occlusions and invalid measurements are separate. The 0.14 px disparity scatter, 0.3% unit and frame terms and approximately 1.7693% persistent term are assumptions. Neither a measured installed loss rate nor a minimum fill guarantee follows. Exact mounted optics, SKU geometry, thermal behavior and motion limits remain open.

[Controller reference](../../research/industrial/gst-audit-2026-12-17/hardware-evidence.json) describes a simulation envelope with a geometry mismatch. Actual acceleration, braking and electrical limits remain open. The [runtime evidence configuration](../energy_config.json), [fixed battery assumptions](../../research/industrial/p40-safety-2026-12-17/p40-energy.json) and [control references](../../research/industrial/p40-safety-2026-12-17/p40-control.json) describe estimates. No validated rover recharge time, automatic battery swap, hardware authorization or unrestricted operation is implied.

## Cost and source files

Use [revision 2 PDF](../../output/pdf/gray-matter-gst-bom-2026-12-17-v2.pdf), [revision 2 equipment ledger](../../research/industrial/gst-audit-2026-12-17/cost-ledger-v2.json) and [sensor offer](../../research/industrial/gst-audit-2026-12-17/safety-sensors-v2.json). Fixed equipment USD 528,000 and mobile equipment USD 52,816.25 add to USD 580,784.25. Included components have no second charge. The scenario has mixed tax bases and unpriced delivered installation costs. [Prior ledger](../../research/industrial/gst-audit-2026-12-17/cost-ledger.json) is provided solely for the superseded pricing reference.

[Robotnik source manifest](../mobile_assets/sources.json) records upstream origin and hashes. Seven Xacro files are included for offline hardware checks. The source manifest also describes original conversion inputs. Runtime uses the packaged converted meshes. Those Xacros are reference excerpts from vendor packages and require their upstream dependencies if used independently with ROS. Retain both [description license](../mobile_assets/robotnik_description-LICENSE.txt) and [sensors license](../mobile_assets/robotnik_sensors-LICENSE.txt) plus the [Three.js notice](../../vendor/three/LICENSE). Organizer hangar and aircraft models, external datasheets, third-party drivers, account details and measured clouds are excluded. Supply the original hangar separately by hash following the [setup instructions](../../README.md). Review dependency terms, including libigl, and any asset redistribution rights before sharing.

## Reproduction

Use the standard-library [inventory check](check_package.py) before installation. It runs the [annex check](check_annex.py). After installation the preserved [hardware checker](../../research/industrial/gst-audit-2026-12-17/check_hardware.py) accepts an optional local run folder.

```powershell
py -3.11 -I -B rebuild/portable/check_package.py --pristine
.venv\Scripts\python.exe -B research/industrial/gst-audit-2026-12-17/check_hardware.py
.venv\Scripts\python.exe -B -c "from rebuild.runner import SAFETY,mobile_settings; print(mobile_settings(SAFETY))"
```

The standalone hardware checker reads the base model and therefore reports that its camera name differs from Safety. Inspect the active profile separately as shown, and check a completed run's fusion.json and safety-sensors.json for its recorded selection. A physical acceptance hold is expected.
