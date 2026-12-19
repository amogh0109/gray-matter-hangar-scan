# Fixed and moving viewpoints · bounded tests · 17 December 2026, Central

**Whole-object coverage within 3 mm remains 90.3073%, and 99.9325% within 100 mm** on the [release 07 independent assessment](../../analysis/reports/20261217-release07-envelope-787.md). The same million samples yielded 90.2338% and 99.8960% fixed alone. Adding the rover increased those by 0.0735 and 0.0365 percentage points. Strictly above 98% needs at least **76,928 additional net hits**, strictly above 99% needs 86,928. No new run is scored here. The denominator remains the whole object. Actual tire contact requires separate physical evidence and is outside this test.

**First full trial to prioritize if authorized for acquisition:** keep S01/S03 low and preinstall **S02 at (+39.25, 0, 7.65) and S04 at (−39.25, 0, 7.65) m** on opposing 6 m end catwalks. These are nominal optical centers in hangar coordinates. Preserve the remaining 14 P40s and the rover. This pair loses the fewest existing viewing sources by the cell criterion below, keeps 16 fixed sensors, introduces two distinct views and requires no in-run move. Reacquire all stations since supports and shadows change. This does not establish a gain or predict 98%. No layout or runner was changed.

## Measured sources and empty-hangar checks

[Diagnostic script](view_options_20261217.py) uses the [measured handoff](../../rebuild/mobile_gaps.py), estimated station origins and [release 07 optics](release07/sensors.json). All 698,731,121 fixed return counts reconciled to 10,454 occupied 0.5 m cells, median six supporting stations. 478 had at most two. Each bit is station ID minus one, with S10 skipped. Removal columns are exact changes in the archived support mask **before** any replacement measurements. They describe cells, not surface area. Replacement sites were chosen from the existing hangar geometry and measured source redundancy only.

[MuJoCo](../../rebuild/engine_scene.py) tested nominal sightlines against the empty hangar and [GST seating](p40_gst_checks.py) against the full fixture models with the existing setup perturbation seed 42017. Every case passed **48/48 seats and zero unexpected hangar contacts**. Each set of replacement sites admitted a structural sightline to all 10,454 cell centers from at least one site. This coarse gate does not test object self-occlusion, reflections, other fixtures, access or structural approvals. No object mesh, true acquisition pose, scoring map or synthesized surface return entered these checks.

| Preinstalled change vs [release 07](trial-p40-gst.json) | Cells left unsupported | Cells dropping from ≥2 to <2 | Weak cells with distinct direction | Also ≤3 mm nominal pitch |
|---|---:|---:|---:|---:|
| S01/S03 to opposing end centers, eye 13.65 m | 187 | 463 | 322 | 92 |
| S01/S03 to end centers, eye 7.65 m | 187 | 463 | 324 | 130 |
| S02/S04 to end centers, eye 7.65 m | **0** | **20** | 324 | 130 |
| [S05/S07/S16/S17 lowered to 7.65 m](trial-p40-gst-multi.json) | 38 | 113 | 477 | 318 |
| Prior two rows combined | 38 | 144 | 478 | 364 |

A distinct view is ≥30° from every original supporting direction. Pitch is range × 2π/80,555, so the 3 mm screening distance is 38.46 m on a perpendicular plane. Angular separation is an analysis choice. Neither number establishes 3 mm accuracy. The cells have finite extent and may contain multiple surfaces. S02/S04 still supply **100,962,042 measured points**. Losing none of the coarse cells cannot guarantee unchanged density. The combined six-site option offers more angles at higher risk. A same-pose repeat supplies no new geometric direction but can reduce random gaps. The original three cases were repeated in the five-case check with identical results.

## Moving versus repeated captures

- [Earlier independent one-head test](../../rebuild/native_notes.md#exposure-repeatability-versus-viewpoint--2026-12-17) measured 9.7542% / 38.6710% at 3 mm / 100 mm initially, 14.2999% / 38.8009% with a repeat and 19.4043% / 70.1245% with an opposite preinstalled view. The different view beat the repeated exposure by 5.1044 and 31.3236 percentage points respectively. This was an isolated earlier scanner test, not a P40 fleet forecast.
- Of 67 registered D435f captures, only frames 0 and 1 were within 20 mm estimated XY and 1° yaw of each other. Relative to frame 0, frame 1 differed by 0.095 mm XY and 0.006° yaw. Only **4 of 97,835** retained rows were farther than 50 mm from the nearest frame 0 return. Frame 2 differed by 1.651 m and 23.47°, with **16,674 of 95,544** beyond that same distance. This SciPy nearest-neighbor check measures observation differences, including registration error and noise. No area or accuracy inference.
- All 67 native 1280 × 720 depth frames matched their hashes and nonzero counts. At the **same optical origin and axis**, 33,470,556 measured depth sites passed the D435f range. An idealized rectangular window from MR130 focus dimensions and working interval contained 3,075,708 of those, MR60 contained 1,053,665. All views were nonempty. These are D435f samples including background and repeats, never predicted Zivid returns.
- At the estimated stops, 509 measured-map cell centers passed the D435f angular and Z gate, 910 in the union with +15° and +30° virtual aim. MR130 gave 151 and 400. MR60 gave 0 and 5. The MR60 contradiction with nonempty measured pixels illustrates the coarse cell-center error. The optimistic any-aim radial gate admitted 2,860 / 1,111 / 41 centers respectively. No arm travel, calibration, obstruction or mounting feasibility inferred. A narrow scanner needs its own route and pose validation. Replaying the D435f route is a poor head comparison.

## Hardware and next decision

[Rule 4](../../CHALLENGE.md) and [the inventory review](rover-manipulator-rules-20261218.md) distinguish the factory-product interpretation from the project's conservative 16 + 4 reservation. Two more P40s would make 22, or 19 if the factory rover counts once. Current [ID checks](../../rebuild/mobile_clearance.py) allow at most 16 fixed IDs. Adding two would entail 5,227,375,060 extra directions and about USD 65,996 for two supported kits at the [prior BOM estimate](gst-audit-2026-12-17/hardware-correction.md), plus integration. For one new mobile perception product use 15 fixed + 4 existing + 1 new under conservative counting. S02 alone removes no uniquely supported cells and leaves ten below two sources. Compare with a 15-head unchanged-rover control and a rigid-head control before crediting actuation.

Sources checked 17 December Central. [Leica P40](https://leica-geosystems.com/products/laser-scanners/scanners/leica-scanstation-p40--p30) is a legacy instrument. [Hersch](https://www.hersch.shop/p/leica-scanstation-p40-gebraucht-wie-neu-ex-demo-1-jahr-leica-garantie) listed article 827494 ex-demo at EUR 27,360 including tax, without evidence for fleet quantity. [GST installation limits](p40-gst.md) remain. One optional [ZVD2P-MR130](https://www.zivid.com/hubfs/User%20guides%20and%20datasheets/Zivid%202%2B%20MR130%20Datasheet.pdf#page=5) uses 0.8–2.7 m and 790 × 650 mm at 1.30 m. Alternative [ZVD2P-MR60](https://www.zivid.com/hubfs/User%20guides%20and%20datasheets/Zivid%202%2B%20MR60%20Datasheet.pdf#page=5) uses recommended 0.3–1.1 m and 570 × 460 mm at 0.60 m. Both are 2448 × 2048, [USD RFQ](https://www.zivid.com/en/quote-request). Exact [mount, power, CAD and wrist integration](rover-mount-options-20261218.md) remain GAP. No mixed sensor package qualified.

Reproduce from repository root with the existing environment and retained release 07 result directory. Each command reads only the data needed for its selected check. No acquisition or output cloud.

```powershell
.venv-rebuild/Scripts/python.exe -B -m research.industrial.view_options_20261217 $resultDirectory
.venv-rebuild/Scripts/python.exe -B -m research.industrial.view_options_20261217 $resultDirectory --frames-only
```
