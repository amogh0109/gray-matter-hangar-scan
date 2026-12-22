# GrayMatter development scan

> **Historical archive.** This document records an earlier experiment. Its original runnable source and installation files are in the [pre-cleanup revision](https://github.com/amogh0109/gray-matter-hangar-scan/tree/b73748007d35f6df84e5678fe4b104267524f99c). For the current fresh R11 workflow, see the repository README and portable setup.

This is a repeatable scan of the supplied hangar and 787-10, using a fixed drive
program and a simulated vertical lidar. It is a development replay. It does not
search for unknown objects or establish challenge compliance.

## Run on Windows

From the repository root, use 64-bit Python 3.11 in PowerShell. The first two
commands are only needed to set up a new environment.

```powershell
py -3.11 -m venv .venv-sim
.\.venv-sim\Scripts\python.exe -m pip install -r sim\requirements.txt
.\.venv-sim\Scripts\python.exe sim\run.py
.\.venv-sim\Scripts\python.exe sim\verify.py
```

The generator needs the original binary files `public/models/Hangar_model.stl`
and `public/models/b787_10.stl`, plus `public/robot/sensor.json` containing the
robot name, base sensor model and its XYZ origin in metres. It reads these
locally, overwrites the three replay files in `public/run` and checks them.
The last command repeats the checks without running the simulation. The
reference run took about three seconds of generation time on this Windows host.

## Motion and measurements

* The TurtleBot3 Burger starts near a surveyed launch mark at (-29, -20)
  facing +X. It drives a rounded 74 by 40 m loop with 8 m corner radii, then
  follows an S turn into the central aisle to see underneath. The final
  straight ends near (25, 2). Travel is 283.40 m at up to 0.18 m/s with
  two-second speed ramps. The simulator perturbs each motion increment.
* The standard LDS-01 scans horizontally. For this experiment the simulated
  [Hokuyo UTM-30LX-EW](https://www.hokuyo-aut.jp/search/single.php?serial=170)
  sits 120 mm above the LDS origin, at (0, 0, 0.302) m in the robot frame.
  This extra scanner and its bracket are assumed, separate from the stock GLB.
  Its scan plane is perpendicular to travel. Angles increase from robot left
  (+Y) through vertical (+Z) toward robot right (-Y).
* The manufacturer specifies 270° at 0.25° resolution, 25 ms per scan and a
  0.1–30 m rated range on a white target. We simulate the upward sector from
  -2° through 182° inclusive (737 beams), retaining one profile in 17 at the
  native 40 Hz, or one every 425 ms. Each profile is treated as instantaneous.
* Embree traces each beam against both meshes in one scene. The nearest
  intersection wins, including when hangar geometry blocks an aircraft
  surface. No geometry is sampled to generate points. The single-return
  model adds 0.02° RMS pointing jitter, 5 mm range bias and 10 mm Gaussian
  range deviation to 10 m, rising to 30 mm beyond 10 m. The deviations use
  the published white-target repeatability limits. The bias, jitter and
  dropout model are assumptions. Lost returns become more likely at long
  range and shallow incidence. Distances are rounded to millimetres.

## Information boundary

1. `pipeline.py` plans motion without scene inputs. It integrates noisy wheel
   distances and gyro increments from the surveyed prior. No truth poses
   enter registration. The simulated initial uncertainty is 8 mm per axis
   and 0.02° in yaw. The encoder has a 0.05% scale error and 0.25 mm noise
   per increment. The gyro has 0.000015° bias and 0.002° noise per increment.
   These are illustrative calibrated odometry assumptions.
2. `simulator.py` owns the STL loader, simulated drive, ray hits and truth
   diagnostics. `run.py` gives registration only estimated poses, the fixed
   mount, noisy ranges and a distance query on a separate empty-hangar scene.
   Registration transforms measured ranges along nominal beams and retains
   points at least 25 cm in front of the expected map return. It excludes
   the mapped perimeter, floor, crane region and northeast stairwell using
   conservative hangar bounds. This can discard real surfaces near fixtures.
3. Only after each batch is stitched does the audit compare retained indices
   to first-hit labels and positions. No audit value selects points or
   corrects poses. The sample-specific verifier also checks that the cloud
   spans the expected broad extent and contains no background hits.

## Output and reference checks

The STLs are already in the same right-handed, Z-up metre frame. Both scales
are 1 and both offsets are zero. In `scan.json`, each frame contains elapsed
seconds, estimated x and y in metres, unwrapped yaw in radians and a cumulative
exclusive point index `end`. Empty profiles repeat the preceding index.
`points.bin` contains little-endian float32 XYZ triples in profile and beam
order. `scan.ply` has a binary PLY header followed by those same bytes.
The verifier checks the payloads, profile ordering, range, timing, pose changes
and the alignment of each point with its assigned vertical scan plane.

| Seed 787 reference run | Measurement |
| --- | ---: |
| Simulated acquisition time | 1,576.75 s |
| Profiles | 3,711 |
| Beams traced | 2,735,007 |
| In-range first hits on aircraft / hangar | 467,843 / 1,338,072 |
| All valid noisy measurements | 1,724,438 |
| Retained aircraft / hangar returns | 454,905 / 0 |
| Estimated XY position error, RMS | 27.7 mm |
| Distance to corresponding true beam hit, RMS / 95th percentile | 36.9 / 60.3 mm |
| Clearance lower bound to aircraft / hangar excluding floor | 1.635 / 2.771 m |

Clearance uses a 0.20 m radius, 0.40 m high envelope for the base and assumed
mount. The audit bounds groups of 16 consecutive path segments with overlapping
endpoint boxes, padded by the radius and an additional 10 mm for curvature.
It checks box separation against every triangle's bounding box, excluding the
supporting slab and bounding geometry above 6 m by vertical distance. A zero
bound stops the run. This is a conservative path check for the demo, without
individual moving-link contact detection.

The hit displacement includes range, pointing and registration errors. It is
not a nearest-surface score or a coverage percentage. Occluded and upward-facing
surfaces remain incomplete. This run omits full sensor optics, intra-scan
motion, battery and charging, detailed mount mechanics and autonomous replanning.
