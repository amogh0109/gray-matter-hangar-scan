# Hangar Scan Lab

> **Historical archive.** This document records an earlier experiment. Its original runnable source and installation files are in the [pre-cleanup revision](https://github.com/amogh0109/gray-matter-hangar-scan/tree/b73748007d35f6df84e5678fe4b104267524f99c). For the current fresh R11 workflow, see the repository README and portable setup.

**Current development** uses the [MuJoCo and Pygame rebuild](rebuild/README.md). Follow the [17 rules](RULES.md), [FAQ](CHALLENGE.md) and [project requirements](AGENTS.md). The mandatory library simulator supersedes previous custom simulation requests.

Double-click [Launch Scan Lab.cmd](Launch%20Scan%20Lab.cmd) for the recorded MuJoCo run. Press Enter to simulate the 787 again, or drop another STL. The [web runner](http://127.0.0.1:5186/) accepts new uploads and serves measured PLYs and logs. Run these commands from the project root after [installation](rebuild/README.md).

```powershell
.venv-rebuild\Scripts\python.exe -m rebuild.app --layout trial-p40-gst
.venv-rebuild\Scripts\python.exe -m rebuild.app --web --layout trial-p40-gst
```

## Measured 787 run with tripod supports · 17 December 2026

**90.3013% whole-object coverage within 3 mm and 99.9329% within 100 mm** on the [same independently evaluated cloud](analysis/history/20261217-040438-708944-dual-increment-b0b37e0792ee102fba309f8f.json). The rover added 0.0675 and 0.0369 percentage points. Filtered RMS rose from 1.4586 to 2.8355 mm. This engineering trial uses sixteen upright P40 heads and a single RB-KAIROS. Exact export grid, installed sensor accuracy, charging, integration and exhaustive collision checks remain open. See the [rule review](rebuild/README.md#rule-review).

[Watch onboard](http://127.0.0.1:5186/?run=b0b37e0792ee102fba309f8f&t=68&camera=large&play=1) · [Explore the scan](http://127.0.0.1:5186/?run=b0b37e0792ee102fba309f8f) · [Pygame overview](.rebuild-runs/b0b37e0792ee102fba309f8f/desktop.png) · [Tripod](.rebuild-runs/b0b37e0792ee102fba309f8f/S01.png) · [Rover](.rebuild-runs/b0b37e0792ee102fba309f8f/rover.png) · [Download merged PLY, 8.43 GB](http://127.0.0.1:5186/runs/b0b37e0792ee102fba309f8f/merged.ply) · [Export ZIP64 to a large drive](http://127.0.0.1:5186/runs/b0b37e0792ee102fba309f8f/bundle.zip) · [Timing and battery assumptions](http://127.0.0.1:5186/runs/b0b37e0792ee102fba309f8f/timing.json) · [Reproduce](rebuild/README.md#p40-acquisition-and-local-evidence-exports)

## Earlier experiments

**P40 head-only comparison** · The [independent measurement](analysis/history/20261217-035348-174842-dual-increment-13c1b0b6cf0a5acbd2b1af28.json) reached **90.3332% within 3 mm and 99.9291% within 100 mm**. This earlier installation omitted tripod legs. [Watch replay](http://127.0.0.1:5186/?run=13c1b0b6cf0a5acbd2b1af28&t=68&camera=large&play=1) · [View audit](.rebuild-runs/13c1b0b6cf0a5acbd2b1af28/bundle-check.json)

**Upright sixteen-head Focus trial** · [Measured whole-object coverage](analysis/history/20261217-032822-303276-dual-increment-2c3ead350e712ec8ec80728c.json) was **64.0236% at 3 mm and 99.9133% at 100 mm**. The rover reached 37 of 51 proposed goals before a conservative hull stop. The odometry fallback degraded point accuracy. [Replay](http://127.0.0.1:5186/?run=2c3ead350e712ec8ec80728c&t=68&camera=large&play=1) · [Audit](.rebuild-runs/2c3ead350e712ec8ec80728c/bundle-check.json) · [P40 engineering assumptions](rebuild/native_notes.md)

**Full 1/1 nine-head trial with mobile inspection** · [Independent evaluation](analysis/history/20261217-031620-658277-dual-increment-949c5de52cf0bf7d56d33eff.json) measured **66.9012% whole-object coverage at 3 mm and 99.4582% at 100 mm**. This setup fell below the 3 mm target. The rover reached its budget at 9/23 proposed stops. The inverted roof installation is unverified.

[Watch onboard](http://127.0.0.1:5186/?run=949c5de52cf0bf7d56d33eff&t=68&camera=large&play=1) · [Inspect the scene](http://127.0.0.1:5186/?run=949c5de52cf0bf7d56d33eff) · [Merged cloud, 2.55 GB](http://127.0.0.1:5186/runs/949c5de52cf0bf7d56d33eff/merged.ply) · [Full native measurement notes](rebuild/native_notes.md)

**Historical engineering baseline · 1/16** — [0.8271% whole-object coverage within 3 mm](analysis/history/20261217-025628-775347-mobile-pair-155f69121819805c84df91cf.json) with the rover and 0.8160% fixed-only. The mobile gain was 0.0111 percentage points. [Play onboard footage](http://127.0.0.1:5186/?run=155f69121819805c84df91cf&t=68&camera=large&play=1) · [Inspect the 3D run](http://127.0.0.1:5186/?run=155f69121819805c84df91cf) · [Download merged PLY](http://127.0.0.1:5186/runs/155f69121819805c84df91cf/merged.ply) · [Evidence and limitations](rebuild/README.md#verified-116-run).
    
[Play the previous 1/32 onboard replay](http://127.0.0.1:5186/?run=9df44b140669ff42fb2dad1a&t=48&camera=large&play=1) or [inspect the combined scan and route](http://127.0.0.1:5186/?run=9df44b140669ff42fb2dad1a). For live footage start a new run and keep its page open through the fixed survey. The camera shows the simulated D435 optical view. See [measured outputs](rebuild/README.md#native-exploration-demo) and [reproduction steps](rebuild/README.md#onboard-workflow--2026-12-17).

[Previous 1/32 measurement](analysis/history/20261217-024641-245202-mobile-pair-9df44b140669ff42fb2dad1a.json) at 3 mm over the whole object increased from 0.2167% to 0.2389% with the rover (+0.0222 percentage points). Filtered point-to-mesh RMS worsened from 1.7325 to 12.9946 mm.

Open the [historical fixed-only native 1/32 replay](http://127.0.0.1:5186/?run=dd19254eb74e2d17ecd830d5) or inspect the [measured demo and test record](rebuild/README.md#verified-demo). See [validation and open requirements](rebuild/README.md#rule-review) before using the results. This is a local development build.

**Current native 1/32 demo** · [Offline whole-object 787 coverage within 3 mm](.rebuild-runs/engine-787-real-01/whole-3mm.json) was **0.2167%**. The rover contributed no points to this cloud. The coverage figures below belong to a separate historical simulation.

## Archived custom simulator and historical experiments

[Industrial hardware research and eligibility](research/industrial/README.md) tracks the stricter project rule effective December 17, 2026. The existing replays, mast film and measured baselines are historical development artifacts. Recheck every component before reuse.

[Archived 787 baseline](http://127.0.0.1:5173/?fixed&dense&raised&roof) · [Robot motion preview](http://127.0.0.1:5173/?fixed&dense&raised&roof&mobile) · [Three test objects](http://127.0.0.1:5173/?test=spool) · [Download fixtures](public/challenges/three-test-objects.zip)

**Whole-aircraft coverage within 3 mm is 62.9424%** for the [nine fixed stations](public/fixed/raised/refined/roof/results.json). S01 through S04 are at floor level, S05 through S08 use the raised catwalk mounts and S09 is inverted at the roof. S10 is retired. Its [ten-station replay](http://127.0.0.1:5173/?fixed&dense&raised&roof&bottom&under) remains available for comparison only.

[Experiment and research history](EXPERIMENTS.md) records changes, findings, comparisons and archived metrics. See the [project logging rule](AGENTS.md). Standard evaluation commands append results automatically. Set the optional `SCAN_CHANGE` environment variable before a run to include the change description. Add research links and the interpretation of the results directly to the log.

[Nine scanners · top view](http://127.0.0.1:5173/?fixed&dense&raised&roof&top) adds the inverted roof scanner. Use **S09 gains** to see the new 3 mm hits.

[Fixed LiDAR coverage](http://127.0.0.1:5173/?fixed) compares eight FARO stations, the floor and catwalk groups, or each scanner individually. See [placement, results and reproduction](FIXED.md).

Run `npm.cmd run dev` from the project folder and open [Scan Lab](http://127.0.0.1:5173/). The Windows environments and local sample assets are already installed. If the server is already running, just open the link.

## Compact robot preview

From the raised nine-station view, open **Robot preview**. **Top** and **Overview** show the proposed floor path in purple through the aircraft, with orange stop markers. **Robot close** follows the base. Use **Play**, scrub or choose a stop to inspect the six joint angles and the stations that observed the target. The orange target is a registered fixed return. The robot has no wrist returns. **Fixed baseline** returns to the measured coverage and PLY.

The [planner](https://github.com/amogh0109/gray-matter-hangar-scan/blob/b73748007d35f6df84e5678fe4b104267524f99c/sim/mobile_plan.py) uses quarter-resolution registered XYZ streams from S01–S09. It proposes views near low, sparsely measured surfaces. It cannot discover a completely unseen surface from those endpoints alone. The [preview](https://github.com/amogh0109/gray-matter-hangar-scan/blob/b73748007d35f6df84e5678fe4b104267524f99c/src/mobile.js) uses the [route](public/mobile/route.json) and [mount and poses](public/mobile/poses.json) at load time. It displays the aircraft for context and does not load the offline coverage map. The [arm animation](https://github.com/amogh0109/gray-matter-hangar-scan/blob/b73748007d35f6df84e5678fe4b104267524f99c/src/mobile-motion.js) uses the converted [robot assets](public/mobile/assets.json), each stop's yaw and joint solution, and a shared stow pose. The display interpolates turns and arm movements. Wheel articulation, wrist hardware and physical timing remain open.

**Execution is blocked.** Validate the launch and swept volume with local sensing, including deployment to the side. Empty filtered cells may hide obstacles. Check the tool, cables, joints and moving base for collisions. Verify stereo visibility, calibrate and localize the wrist, register each scan with uncertainty checks, then replan from measured returns. The short wrist cannot reach the central underside at close range. A separate longer-range view needs testing. The comparison keeps the entire object in the denominator.

With the fixed recordings and robot assets present, run the following from the root to refresh the plan and verify the preview. Reload the viewer after regenerating the files. These commands do not acquire scans.

```powershell
.\.venv-analysis\Scripts\python.exe sim\mobile_plan.py
.\.venv-analysis\Scripts\python.exe sim\test_mobile_plan.py -v
node --test tools/mobile-preview.test.mjs
```

See [fixture instructions](public/challenges/README.md) for verification and packaging.

## Original TurtleBot3 replay

- **Play** advances the replay. Use the timeline, speed selector, reset and skip-to-end controls. The opening frame is 18% into the route to show returns immediately.
- **Overview** resets the camera. Drag to orbit, wheel to zoom and right-drag to pan. **Top** shows the route, **Robot** follows the scanner, and **Cloud** isolates the recorded points. **Layers** controls the cutaway, crane, aircraft, robot, path, returns and rays. The robot marker is enlarged for visibility. Models are at 1:1 scale.
- **Run** displays metrics for the entire recording. Change the number of retained profiles per second or the noise seed, then run again. A new run replaces the previous PLY and replay after verification and offline measurement. Do not launch concurrent CLI and browser scans.
- **PLY** downloads the full cloud in world metres, even during playback. **Brief** displays the [extracted question and rules](CHALLENGE.md). **Sample BOM** opens the organizer's reference PDF.
- The static build (`npm.cmd run build`) contains a replay. Running the Python simulation from the browser requires the local development server.

## Rerun the TurtleBot3 simulation

Run the default simulation, checks and measurement together with `npm.cmd run scan`. For a different experiment, `npm.cmd run scan -- 2 42` uses 2 retained profiles per second and noise seed 42. Reload the browser after a command-line run. Use the Run panel to run directly from the browser. The default uses one of every 17 profiles at 40 Hz and seed 787.

| Component | Entry point |
| --- | --- |
| Motion, estimated poses, registration, background rejection | [sim/pipeline.py](https://github.com/amogh0109/gray-matter-hangar-scan/blob/b73748007d35f6df84e5678fe4b104267524f99c/sim/pipeline.py) |
| Scene, first-hit ray measurements, noise and independent audit | [sim/simulator.py](https://github.com/amogh0109/gray-matter-hangar-scan/blob/b73748007d35f6df84e5678fe4b104267524f99c/sim/simulator.py) |
| Export and replay format | [sim/run.py](https://github.com/amogh0109/gray-matter-hangar-scan/blob/b73748007d35f6df84e5678fe4b104267524f99c/sim/run.py) and [simulation notes](sim/README.md) |
| Standalone surface metrics and tests | [analysis/evaluate.py](analysis/evaluate.py) and [method](analysis/README.md) |
| Visualization, camera, layers, timeline | [src/scene.js](https://github.com/amogh0109/gray-matter-hangar-scan/blob/b73748007d35f6df84e5678fe4b104267524f99c/src/scene.js) and [src/main.js](https://github.com/amogh0109/gray-matter-hangar-scan/blob/b73748007d35f6df84e5678fe4b104267524f99c/src/main.js) |
| Robot source files, conversion and license | [TurtleBot3](tools/robot/README.md) |
| Added vertical lidar and proposed bracket | [Hokuyo model](public/scanner/README.md) |

The default run travels a fixed loop and a central aisle pass. The simulator loads both STLs for occlusion and simulated returns. The scanner pipeline uses estimated poses and the known hangar. Offline metrics use the completed cloud and aircraft geometry. The renderer displays the reference mesh for inspection. The additional scanner and mount are a design assumption.

The starter does not yet search unknown layouts, plan around unfamiliar objects, simulate battery and charging, or perform full moving-part collision detection and logging. The website is local and uses the supplied sample. Arbitrary STL upload, hosting and the final submission documents are future work.

## Local inputs and reproduction

The organizers require sign-in to download the files. Keep the originals local. For a new checkout, put the [hangar STL](https://gmr-hack-26.vercel.app/environment) at `public/models/Hangar_model.stl`, the [aircraft STL](https://gmr-hack-26.vercel.app/sample-submission) at `public/models/b787_10.stl` and the [sample BOM](https://gmr-hack-26.vercel.app/files/sample-bom.pdf) at `public/docs/sample-bom.pdf`. The downloaded hangar has 34,156 triangles, which differs from the environment page. Both inputs are already in the same frame.

From PowerShell with Node.js and 64-bit Python 3.11 (tested with Node 25.2.1, npm 11.6.2 and Python 3.11.9), run the following commands once on a fresh checkout.

```powershell
npm.cmd ci
python -m venv .venv-sim
.\.venv-sim\Scripts\python.exe -m pip install -r sim\requirements.txt
python -m venv .venv-analysis
.\.venv-analysis\Scripts\python.exe -m pip install -r analysis\requirements.txt
npm.cmd run scan
npm.cmd run dev
```

Check results in [scan.ply](public/run/scan.ply), [scan.json](public/run/scan.json) and [metrics.json](analysis/metrics.json). The 3 mm and 100 mm estimates have different meanings. The brief specifies 3 mm coverage. The 100 mm figure is a separate diagnostic. The offline tool samples one million surface locations and reports uncertainty.
