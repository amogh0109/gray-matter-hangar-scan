# Fixed MuJoCo measurements · 17 December 2026

**Whole-object coverage within 3 mm on the 787 was 0.2167% at 1/32 and 0.0141% in preview.** Nine fixed stations alone at these coarse resolutions produce sparse clouds. The 206,359 accepted 1/32 returns had 1.7325 mm RMS point-to-surface error. That error describes the returned points only. At 1/32 the angular step is about 4.91 mrad, or 49 mm transverse spacing at 10 m. The archived selective refinement result uses a different acquisition policy and cannot transfer to this implementation.

## Reproduce

From the project root, with the shared Python 3.11 environment installed, choose a fresh output directory. The first command runs a small live simulation. The second opens the desktop with native 1/32 selected for the next run. The third runs the engine checks.

```powershell
.\.venv-rebuild\Scripts\python.exe -m rebuild.engine public/challenges/die/die.stl .rebuild-runs/my-die-preview --profile preview
.\.venv-rebuild\Scripts\python.exe -m rebuild.app --profile 1/32
.\.venv-rebuild\Scripts\python.exe -m rebuild.engine_tests -v
```

For headless native acquisition use the first command with a fresh destination and `--profile 1/32`. Input STLs are in metres, Z up. The standalone engine takes `--workers 1` through `6` (default 4) and `--seed` (default 42017). Desktop M cycles the next profile. The shared runner and engine expose the same five choices. Smoke tests skip rows and columns of 1/32 for computing speed. The three fractional choices cover the entire configured dome at a documented resolution. Historical adaptive tiles and legacy data are unavailable in live execution.

| Profile | Sampling per head | 9-head rays | Range bytes alone | Runner free space, MiB¹ | Sample budget, s² |
|---|---|---:|---:|---:|---:|
| preview | smoke test 320 × 133, stride 4 | 383,040 | 1,532,160 | 521 | 6.598 |
| medium | smoke test 640 × 266, stride 2 | 1,532,160 | 6,128,640 | 548 | 6.598 |
| 1/32 | native 1,280 × 533 | 6,140,160 | 24,560,640 | 653 | 6.598 |
| 1/20 | native 2,048 × 853 | 15,722,496 | 62,889,984 | 872 | 14.319 |
| 1/16 | native 2,560 × 1,067 | 24,583,680 | 98,334,720 | 1,075 | 22.390 |

1. Calculated for all nine fixed heads. NPZ also holds angles, estimates, archive headers and 4 bytes per retained index. PLY adds 12 bytes per retained point and a header. Measured 787 NPZ totals were 1,630,650 bytes preview and 25,530,994 bytes at 1/32. Corresponding PLY sizes were 154,615 and 2,476,448 bytes. [Runner](runner.py) checks 512 MiB plus 24 bytes per ray and upload bytes where applicable. Table rounds up before uploads. Standalone [engine](engine.py) reserves 256,000,000 bytes plus 24 per ray. Both coarser smoke modes and all native grids have parameter checks. Full scans through 1/32 were exercised. **1/20 and 1/16 were only checked for configuration and raster generation.** Memory peaks and wall times for larger modes remain unknown. The engine traces 64 columns per batch, retains nine range rasters and processes a head at a time for filtering. Limit workers to reduce concurrent scratch memory. Above 3 million directions per head the engine refuses the profile.
2. Calculated from the full underlying mode, including for smoke tests. Assume nine simultaneous devices and take the larger of directions divided by 122,000 measurements/s (noise reference) and columns divided by twice the 97 Hz vertical limit. The 32 W sample energy must fit one charged pack per head. This checks a lower budget under assumptions. Quality, averaging, selected unambiguity interval, drive, control, transfer, idle and recharge timing remain unverified. Successful runs leave `duration_s` null. `processing_wall_s` measures local fixed simulation and writing, excluding offline scoring.

## Data and trust boundary

* [Scene](engine_scene.py) loads the uploaded object solely for MuJoCo measurement and collision physics. [MuJoCo mj_multiRay](https://mujoco.readthedocs.io/en/latest/APIreference/APIfunctions.html#mj-multiray) traces first hits against the hangar, object and other scanners. It excludes the emitting body. No hit identifiers leave the measurement stage. S01–S09 only, S09 inverted. Assumed installation variation is ±3 mm and ±1.5 mrad per component.
* [Registration](engine_registration.py) receives unlabelled local observations only. It tries both vertical orientations and fits six pose parameters from the known hangar walls and floor, using an assumed coarse +X installation alignment. Inadequate plane support can stop registration. Symmetric installations, map deviations or major occlusion can give a wrong solution. No fiducials. The filter rejects points within 40 mm of the shell or floor and 200 mm of an estimated scanner origin, then requires a return over 60 mm ahead of the empty-map hit. This may remove real near-contact surfaces. No change to scoring area.
* `run.json` provides estimated stations, sample endpoints, counts, collisions and acquisition settings. Each `evidence/Snn.npz` contains estimated `origin`, local-to-world `rotation`, 1D nominal `azimuth` and `elevation` radians, unfiltered float32 `ranges[azimuth,elevation]` in metres, and `selected` flat C-order indices. NaN means unobserved. A finite ray constrains a sight line only. Gaps between beams remain unknown. [Tests](engine_tests.py) reconstruct each exported XYZ from these indices, ranges, angles and estimates, in station order. `scan.ply` is binary little-endian float32 XYZ.
* [Fixed collision check](engine_contacts.py) uses MuJoCo forward kinematics, hull distance queries and libigl/CGAL compiled mesh intersections. A contact stops scanning and records one marker per detected geometry pair at time zero. Coplanar markers are approximate. Containment probes one vertex per mesh, which can miss disconnected components or fail on non-watertight surfaces. No support assemblies, spinning-head swept collision or mobile contact claims.
* [Sensor configuration](sensors.json) and [industrial evidence](../research/industrial/sensing.md) cover the FARO Focus Premium 200. [FARO manual, printed pp. 42–43](https://tigeo.ru/upload/iblock/d6d/5s0rgd8ujfoi52cwoww7x381sigpg2o2/Rukovodstvo-polzovatelya-FARO-Focus-Premium-_angl_.pdf#page=49) lists resolution choices and default scan area. [FARO datasheet](https://media.faro.com/-/media/Project/FARO/FARO/FARO/Resources/1_BROCHURE/2024/FARO-Focus/PSA/CMO11775_Brochure_FocusPremiumMax_PSA_ENG_LT_Web.pdf?rev=e7b59e77667e4d7daa040fb77767cb3a#page=6) gives instrument limits. Sources reviewed 17 December 2026. Rounded grid sizes, local −60° to +90° elevation, full azimuth, 10% reflectance and 0.5–150 m usable range. Model assumptions include independent 19 arcsec angular scatter, one uniform ±1 mm head bias, 0.3–0.4 mm radial scatter at 10–25 m, an extra 0.1 mm/m radial scatter beyond 25 m and 2% dropout. These distributions and extrapolation need calibration. Beam footprint, grazing incidence, interference, firmware control, roof support and power integration remain gaps.

## Measured files

Offline [evaluation](../analysis/evaluate.py) used 1,000,000 area-weighted samples per object, seed 42, world-frame identity and only the 3 mm coverage radius. Each original output is under `.rebuild-runs/<run>/`, with its PLY, evidence, run record and `whole-3mm.json`.

| Run and snapshot | Whole-object within 3 mm | Accepted / total | RMS mm | Computation s |
|---|---:|---:|---:|---:|
| [engine-787-real-01](../analysis/history/20261217-021527-946391-engine-787-real-01.json) | 0.2167% | 206,359 / 206,359 | 1.7325 | 94.536 |
| [engine-preview-01](../analysis/history/20261217-021336-014931-engine-preview-01.json) | 0.0141% | 12,873 / 12,873 | 1.7603 | 7.181 |
| [engine-die-real-01](../analysis/history/20261217-021616-489612-engine-die-real-01.json) | 0.0920% | 2,166 / 2,166 | 2.3131 | 87.191 |
| [engine-die-preview-01](../analysis/history/20261217-021335-420096-engine-die-preview-01.json) | 0.0059% | 141 / 141 | 2.3284 | 6.950 |
| [engine-manifold-preview-01](../analysis/history/20261217-022043-534548-engine-manifold-preview-01.json) | 0.0075% | 174 / 174 | 2.2737 | 3.468 |
| [engine-spool-preview-01](../analysis/history/20261217-022043-893501-engine-spool-preview-01.json) | 0.0055% | 81 / 81 | 2.4190 | 4.041 |

The two “real” directory names refer to simulated full 1/32 grids. A 787 repeat after moving map-distance rejection before empty-shell retracing took 53.353 s and matched all original NPZ and PLY SHA-256 hashes. The two new fixture runs used the faster filter order. See [experiment history](../EXPERIMENTS.md) for the comparison and gaps.
