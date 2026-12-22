# FARO fixed scanner experiment

> **Historical archive.** This document records an earlier experiment. Its original runnable source and installation files are in the [pre-cleanup revision](https://github.com/amogh0109/gray-matter-hangar-scan/tree/b73748007d35f6df84e5678fe4b104267524f99c). For the current fresh R11 workflow, see the repository README and portable setup.

The [active 787 baseline](http://127.0.0.1:5173/?fixed&dense&raised&roof) uses raised S01 through S09 at targeted full resolution. The [motion preview](http://127.0.0.1:5173/?fixed&dense&raised&roof&mobile) adds no observations. See the [setup and gaps](README.md).

## Archived floor center scanner

S10 has been retired. The following instructions reproduce the archived comparison only.

[Open the ten-station underside view](http://127.0.0.1:5173/?fixed&dense&raised&roof&bottom&under). S10 is an upright FARO on a standard tripod directly beneath S09. The optical center is (0, 0, 1.178) m. The blind cone faces the floor. Use **Inspect S10** to check its position and **S10 gains** to highlight newly qualifying surface samples in teal. The percentages remain for the whole aircraft. **9 · No S10** restores the prior comparison.

The vertical ray from S10 reaches the aircraft after 0.834 m in this sample. That exceeds the 0.5 m minimum range used by this model. Fit is specific to the supplied pose. An unknown object could occupy the center of the hangar. An installation would need to establish clearance before deploying this tripod.

First generate the nine-station datasets described below. Then run the following from the project root.

```powershell
.\.venv-sim\Scripts\python.exe sim/roof.py --bottom
.\.venv-analysis\Scripts\python.exe analysis/bottom_eval.py
.\.venv-analysis\Scripts\python.exe analysis/bottom_eval.py --refined
```

The independent scan uses seed 797. The offline evaluator works in blocks of 400,000 returns and unions the hits with bit 9 of the existing 16-bit masks. All earlier bits and the same million surface samples are preserved. The dense S10 recording alone takes about 4.49 GB. Keep the two S10 recordings under `analysis/.staging/bottom`. The local development and preview servers stream each ten-station PLY on request, appending S10 to the corresponding nine-station data and updating the vertex count. The full-resolution raised export is about 7.03 GB. A static-only deployment can display the map but needs a separate export service or materialized PLY to offer the ten-station download.

## Center roof scanner

[Open the nine-station top view](http://127.0.0.1:5173/?fixed&dense&raised&roof&top). Select **8 · Perimeter** and **All 9 stations** to compare coverage. **S09 gains** highlights samples newly within 3 mm while retaining whole-aircraft figures. **Inspect S09** shows the inverted mount. The PLY download includes the complete eight- or nine-instrument configuration.

The optical center is at (0, 0, 30) m, 1 m below the ridge. A 180° local X rotation points the blind cone toward the roof. The simulated return path includes hangar obstructions such as the parked crane. The cutaway hides the roof and crane in overview. The rigid overhead bracket is illustrative. Structural engineering, movement, calibration, physical support for the targeted sweep and actual time remain unverified.

After creating the original and raised datasets at both resolutions, run the following from the project root. The first command captures independent S09 measurements. The second reuses the eight-station clouds and masks, appends S09 and exports four combinations. Each coverage mask now uses unsigned 16-bit integers with bit 8 assigned to S09. The original eight-station data stay intact.

```powershell
.\.venv-sim\Scripts\python.exe sim/roof.py
.\.venv-analysis\Scripts\python.exe analysis/roof_eval.py
```

See [experiment history](EXPERIMENTS.md) for the numeric comparisons. The dense raised nine-scanner PLY is about 2.54 GB. The browser displays a separate 16 MB sample map.

## Catwalk height comparison

[Open the raised scan](http://127.0.0.1:5173/?fixed&dense&raised). Use the height selector to compare the whole aircraft at the same camera angle and sampling resolution. S05 through S08 move vertically from 13.178 m to 14.178 m. The viewer models a rigid 1 m extension above each tripod. Mount stiffness and vibration are unverified. The same simulated survey and instrument uncertainties apply in both runs.

The four floor scans and their per-sample coverage flags are reused exactly. The elevated scanners repeat both the initial scan and the targeted refinement from their new positions. Both configurations use the same million surface samples. The comparison counts each sample once if any station measures a point within 3 mm.

To reproduce after generating both original datasets, run the following commands from the project root.

```powershell
.\.venv-sim\Scripts\python.exe sim/fixed.py --raised
.\.venv-sim\Scripts\python.exe sim/refine.py --raised
.\.venv-analysis\Scripts\python.exe analysis/fixed_eval.py --raised
.\.venv-analysis\Scripts\python.exe analysis/fixed_eval.py --raised --refined
```

## Targeted follow-up

[Compare the finer scan](http://127.0.0.1:5173/?fixed&dense) with the original in the resolution menu. The selected station group and camera stay fixed. The 1 GB PLY holds the new measurements only.

The follow-up divides each scanner's angular grid into 32 × 32 tiles at 40,960 horizontal steps per turn. It traces fresh noisy rays at native spacing only in tiles containing at least one previously retained measurement. Identical survey estimates, origins and biases make the spacing comparison easier to interpret. A missed patch outside those tiles stays unobserved. This models an angular sampling experiment. Support for arbitrarily targeted tile acquisition, elapsed scan time and physical accuracy have not been established for the device.

| Result | Original | Targeted follow-up |
|---|---:|---:|
| S03 alone within 3 mm | 1.0259% | 6.7793% |
| All stations within 3 mm | 4.3638% | 39.1575% |
| All stations within 100 mm | 93.9798% | 94.9140% |
| RMS of accepted points | 2.3505 mm | 2.3502 mm |
| Total points | 5,308,615 | 84,873,531 |

Among the same million sample locations, 20.17% were less than 15 m from the nearest station and 49.97% were at least 25 m away. The follow-up reached 3 mm on 66.31% of the near group and 23.87% of the distant group. These are straight-line distances without a visibility requirement. Surface orientation and occlusion differ between groups.

After the base run below, generate the second dataset with these commands.

```powershell
.\.venv-sim\Scripts\python.exe sim/refine.py
.\.venv-analysis\Scripts\python.exe analysis/fixed_eval.py --refined
```

## Quarter-resolution baseline

[View the result](http://127.0.0.1:5173/?fixed) with the local Vite server running. Use the dropdown for all scanners, floor, catwalk or a single instrument. Pins select individual scanners. Inspect moves to the first active tripod. Rays shows 34 example accepted returns per active instrument. The Full PLY link always includes all eight stations. The original [rover run](http://127.0.0.1:5173/) is independent.

The display colors one million uniformly sampled aircraft surface locations by their nearest accepted measurement. Teal is at most 3 mm, amber is over 3 mm through 100 mm inclusive, and gray is beyond 100 mm. Click a color to isolate or restore it. The overview draws finite screen dots, so use the calculated area percentages for comparisons. The viewer uses reference surface samples for coloring only. They are excluded from the returned cloud.

## Placement and results

Coordinates in world metres refer to the mirror centre. The deck heights are 0 and 12 m. Each station's distance to the deck directly below is 1.178 m. This run uses the supplied 787-10 at its original transform.

| Station | XYZ (m) | ≤3 mm | ≤100 mm |
|---|---|---:|---:|
| S01 | 39.2, 0, 1.178 | 0.7097% | 18.7367% |
| S02 | 0, −35.2, 1.178 | 0.5468% | 32.4419% |
| S03 | −39.2, 0, 1.178 | 1.0259% | 34.7308% |
| S04 | 0, 35.2, 1.178 | 0.7172% | 32.5345% |
| S05 | 39.2, −22, 13.178 | 0.2593% | 20.3525% |
| S06 | −39.2, −22, 13.178 | 0.3946% | 21.4355% |
| S07 | −39.2, 22, 13.178 | 0.4316% | 21.3847% |
| S08 | 39.2, 22, 13.178 | 0.3179% | 20.4567% |
| Floor combined | S01–04 | 2.9932% | 81.1024% |
| Catwalk combined | S05–08 | 1.4019% | 61.0128% |
| All eight | Union of scans | 4.3638% | 93.9798% |

The full [point cloud](public/fixed/scan.ply) contains 5,308,615 measured points including 8,385 beyond the evaluator cutoff. The [independent check](analysis/faro-metrics.json) reports 2.3505 mm RMS on accepted points. A low RMS can coexist with wide sampling gaps. At quarter resolution the nominal pitch on perpendicular surfaces is 6.14 mm at 10 m and 24.54 mm at 40 m.

## Model and assumptions

- [FARO Focus Premium Scanner](https://3dwarehouse.sketchup.com/model/54dd62fd-6596-476e-bfea-2a1dad5b1eac/FARO-Focus-Premium-Scanner) by Jason K. on 3D Warehouse, including Gitzo tripod. The downloaded GLB is local to this experiment. Model SHA-256 EE419BF2DDACB142C660102778ECCB2B57CD9C14F9C192E0840336DF1B1B6F43. We hide the creator's standalone ground plane and orient the model Z-up. It is a third-party visualization. Verify redistribution terms before publishing the asset.
- [FARO Focus Premium 350 specifications](https://media.faro.com/-/media/Project/FARO/FARO/FARO/Resources/1_BROCHURE/2022/FARO-Sphere/AEC_Focus-Premium/3154_Brochure_FocusPremium_AEC_ENG_LT.pdf). Assume dark-gray matte targets, effective 0.5–150 m. The 360° horizontal and 300° vertical sweep is represented as 10,240 azimuths and 4,267 elevations from −60° to +90° per azimuth, reducing 40,960 steps per revolution by four. Cast first-hit rays against both closed hangar and aircraft. The cutaway only affects the viewer.
- This approximation treats the 19 arcsecond angular figure as independent per-axis Gaussian jitter, uses a uniform ±1 mm per-station range bias, and assumes range noise of 0.3 mm at 10 m and 0.4 mm at 25 m, extended linearly beyond. Assume 2% random lost returns and synthetic survey uncertainty of 1 mm per axis and 5 arcseconds per rotation axis. These are model choices, not verified operating tolerances. The register function uses the noisy survey estimates and commanded directions. It removes known hangar returns with an interior crop and a 50 mm range guard.
- This is an offline placement study. It omits beam footprint and mixed returns, physical scanner-to-scanner occlusion, multi-instrument interference, a survey target solver, full hardware collision validation, timing, and battery modeling. No object geometry enters the registration function. The separate evaluation script uses the sample object's mesh only after scans finish. Local surface coverage results do not establish compliance on unseen objects.

## Reproduce from the project root

Use the environments in [README](README.md). If missing, obtain the GLB from the source above and place it at public/fixed/faro.glb. The following commands replace only fixed scanner outputs.

```powershell
.\.venv-sim\Scripts\python.exe sim/fixed.py
.\.venv-analysis\Scripts\python.exe analysis/fixed_eval.py
.\.venv-analysis\Scripts\python.exe analysis/evaluate.py --cloud public/fixed/scan.ply --identity --output analysis/faro-metrics.json
```

The surface map stores float32 XYZ followed by two byte arrays, one for each radius. Bit i marks whether scanner i+1 covered that sample. Selecting multiple scanners uses the union of bits to avoid counting overlap twice.
