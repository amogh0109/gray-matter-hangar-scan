# Hangar Scan Lab · MuJoCo rebuild

> **Historical archive.** This document records an earlier experiment. Its original runnable source and installation files are in the [pre-cleanup revision](https://github.com/amogh0109/gray-matter-hangar-scan/tree/b73748007d35f6df84e5678fe4b104267524f99c). For the current fresh R11 workflow, see the repository README and portable setup.

This local development runner uses **official MuJoCo 4.2.0** for scene compilation, reference rays, motion and contact queries. NVIDIA Warp 1.6.2 accelerates the full fixed raster using compiled MuJoCo geometries. See [native measurement notes](native_notes.md). Pygame CE hosts the interactive desktop with PyOpenGL rendering. Three.js renders the local web client. Both use [one runner](runner.py) and the same physical input, measurement and motion interfaces. No legacy engine, prerecorded acquisition or online service is used for a new scan.

## Private background service · December 17

[Release 03 private handoff](portable/PRIVATE-2026-12-17.md) · [Deployment guidance](portable/DEPLOYMENT.md) · [Private loopback](http://127.0.0.1:5188/). A background upload uses only the native P40 GST and Safety profile. It returns a scoped job link and downloadable report. The new private backend is separate from the development services below. Its local capacity check currently refuses new uploads. Keep the archive's original score and diagnostics associated with release 01.

## Isolated reproduction · December 17

[Safety run and verification record](portable/RELEASE-2026-12-17.md) · [Onboard playback](http://127.0.0.1:5187/?run=92aec56cda84e4d6a1c0fa33&t=68&camera=large&play=1) · [Upload receipt](http://127.0.0.1:5187/runs/92aec56cda84e4d6a1c0fa33/request.json). This is the clean D435f upload, separate from the historical D435 replay below. The release01 camera index, Safety mesh, run key and logged optical model agree on D435f. A legacy motion-log description still abbreviates the family as D435. Use the recorded profile for identification.

Build once with `python -B -m rebuild.portable.build path/to/ScanLab.zip` from the project root with the pinned local Three.js dependency. Follow the [clean Windows setup](portable/README.md) after extraction on a data volume with sufficient headroom. See [measurement and planning boundaries](portable/BOUNDARY.md). The portable launcher defaults to the Safety D435f trial. The archived run below used the D435 reference.

## Supported 787 replay · 17 December 2026

[Play the simulated onboard view](http://127.0.0.1:5186/?run=b0b37e0792ee102fba309f8f&t=68&camera=large&play=1) or [inspect the 3D scene](http://127.0.0.1:5186/?run=b0b37e0792ee102fba309f8f). The local [launcher](../Launch%20Scan%20Lab.cmd) selects this replay when present. Pygame renders the [full scene](../.rebuild-runs/b0b37e0792ee102fba309f8f/desktop.png), [scanner assembly](../.rebuild-runs/b0b37e0792ee102fba309f8f/S01.png) and [rover](../.rebuild-runs/b0b37e0792ee102fba309f8f/rover.png). Press R for the rover, B for the camera, Space to play and V to change speed.

| Whole-object measurement | Within 3 mm | Within 100 mm | RMS after 100 mm cutoff | Excluded |
|---|---:|---:|---:|---:|
| Fixed P40 heads | 90.2338% | 99.8960% | 1.4586 mm | 116 |
| Same heads plus D435 | **90.3013%** | **99.9329%** | 2.8355 mm | 830,482 |
| Paired coverage gain | +0.0675 pp | +0.0369 pp | | |

The [independent report](../analysis/history/20261217-040438-708944-dual-increment-b0b37e0792ee102fba309f8f.json) uses one million area samples, seed 42. Its 95% sampling intervals are 90.2431–90.3591% and 99.9276–99.9378%. These omit simulator and hardware uncertainty. The [fixed stage](../.rebuild-runs/d566710118fe5f3d9cdc889f/fixed-check.json) was sealed before mobile planning. The [merged file](http://127.0.0.1:5186/runs/b0b37e0792ee102fba309f8f/merged.ply) contains all 698,731,121 fixed and 3,642,845 retained mobile points. The evaluator excluded 830,366 mobile points. Mobile-only accepted RMS was 38.43 mm. The fixed heads already met both numeric targets. The rover added 675 and 369 whole-object sample hits with a loss in point accuracy.

All 52 aims [match measured rows](../.rebuild-runs/b0b37e0792ee102fba309f8f/replay-check.json). The [rover](http://127.0.0.1:5186/runs/b0b37e0792ee102fba309f8f/mobile.json) visited all 52 with 67 decisions, 47 successful near-aim observations, 15 requests for another bearing and five misses even after retry. The [fusion record](http://127.0.0.1:5186/runs/b0b37e0792ee102fba309f8f/fusion.json) accepted 37 corrections and retained odometry for 31 views. [Fixed](http://127.0.0.1:5186/runs/b0b37e0792ee102fba309f8f/physics-seating.json) and [mobile](http://127.0.0.1:5186/runs/b0b37e0792ee102fba309f8f/mobile-physics-seating.json) physics checks matched 48 pad seats and 23 raw installation events. No additional collision or conservative hull stop was logged. Minimum reported map clearance at chosen viewpoints was 1.265 m. This does not bound swept clearance.

[Elapsed time](http://127.0.0.1:5186/runs/b0b37e0792ee102fba309f8f/timing.json) is estimated at 4,922.7 s, comprising 3,246 s for sixteen concurrently operating battery-powered heads and 1,676.7 s for 211.23 m of rover execution. The two local compute stages took 1,032.344 s combined. No time to full coverage established. See [engineering assumptions](native_notes.md), [hardware research](../research/industrial/README.md) and [open requirements](#rule-review) before any deployment claim.

[Point and download audit](../.rebuild-runs/b0b37e0792ee102fba309f8f/bundle-check.json) · [Live frame samples](../.rebuild-runs/b0b37e0792ee102fba309f8f/http-check.json) · [Archive validation](../.rebuild-runs/b0b37e0792ee102fba309f8f/zip-check.json) · [Stream ZIP64](http://127.0.0.1:5186/runs/b0b37e0792ee102fba309f8f/bundle.zip)

The verified archive was 23,398,139,717 bytes and contained 8,524 entries. Save to a sufficiently large volume. This workspace's system volume is too small. Avoid storing and extracting it on the same limited drive. Replay directly from the existing run if installed. ZIP creation timestamps can vary. Compare individual file hashes against the run summary.

## Installation

Windows x64, Python 3.11, NVIDIA CUDA GPU for full fixed acquisition and an OpenGL compatibility driver for desktop display. Use a local NTFS volume with at least 62 GB free for the 16-head trial. Set `.rebuild-runs/native-root.txt` to its absolute data directory if the project volume is too small. Run from the project root. For a clean environment only, install the pinned packages. Node and the locked Three.js dependency are needed for the web client.

```powershell
py -3.11 -m venv .venv-rebuild
.venv-rebuild\Scripts\python.exe -m pip install --no-cache-dir -r rebuild\requirements.txt
.venv-rebuild\Scripts\python.exe -m pip check
npm.cmd ci
```

The local workspace has the required files. On another installation provide the supplied hangar at `public/models/Hangar_model.stl`, the optional sample at `public/models/b787_10.stl`, and [Robotnik assets](mobile_assets/sources.json) under `rebuild/mobile_assets/`. FARO acquisition or replay additionally requires `public/fixed/faro.glb`. [The GLB adapter](fixed_mesh.py) checks its hash. P40 browser and desktop clients load only the selected head. The P40 geometry comes from [the local dimensioned reconstruction](../research/industrial/p40_mesh.py) and the [installation model](../research/industrial/p40_gst.py). Some files are Git-ignored or have redistribution restrictions. If needed, regenerate split robot meshes from the supplied sources with `.venv-rebuild\Scripts\python.exe -m rebuild.mobile_prepare`. No public distribution of the instrument or its derivatives is authorized here. A fresh public repository alone is insufficient today.

For the organizer files, use the [Environment download](https://gmr-hack-26.vercel.app/environment). The matching SHA-256 values are `cb89b50e0e96f290c0e971c1e5ae00c18b4b4fd3ed5c4d58014fffac062ab006` for the hangar and `cb5801c67d1f62e6613a1ff15d5ea2f5dca1973844ff40ac70bd8271c1eb5711` for the sample aircraft. The latter is needed only for sample acquisition and independent evaluation. Do not expose it to planning. Use PowerShell to point new native jobs at the large data volume.

```powershell
New-Item -ItemType Directory -Force .rebuild-runs, F:/GrayMatter-runs | Out-Null
Set-Content -Encoding utf8 .rebuild-runs/native-root.txt 'F:/GrayMatter-runs'
Get-FileHash public/models/*.stl
```

## Run

- Double-click [Launch Scan Lab.cmd](../Launch%20Scan%20Lab.cmd) for the measured demo. If absent the window opens on the nominal layout. For a fresh P40 desktop start use `.venv-rebuild\Scripts\python.exe -B -m rebuild.app --layout trial-p40-gst`.
- Drop an STL onto Pygame or press Enter to run the 787. Drag to orbit, wheel to zoom, 0 resets, T looks down, C frames the measured cloud, N cycles all station IDs, R follows the rover, Space plays or pauses the executed trajectory, X cycles contacts. F, P and H toggle fields of view, paths and structure. Escape closes the window. These controls never steer the rover.
- Start `.venv-rebuild\Scripts\python.exe -m rebuild.app --web --layout trial-p40-gst` and open [the local web app](http://127.0.0.1:5186/). Choose or drop an STL and start the run, or use **Run supplied 787**. A job link shows progress and reopens its saved report. Download the full PLY, scan log, mobile log and summary. Expand Run details for per-station evidence. Use the viewpoint selector, layer buttons, scrubber and playback speed.
- For batch acquisition and replay, use a **fresh** output folder. Omit `--out` to create an independent job in `.rebuild-runs/`. A completed run can also be rendered with `--snapshot path.png` and `--view rover`, `--view S09`, `--view contact` or `--view home`.

```powershell
.venv-rebuild\Scripts\python.exe -m rebuild.app --scan public\models\b787_10.stl --profile 1/1 --out F:\GrayMatter-runs\my-check
.venv-rebuild\Scripts\python.exe -m rebuild.app --replay F:\GrayMatter-runs\my-check
.venv-rebuild\Scripts\python.exe -m unittest -v rebuild.test_hardware rebuild.engine_tests rebuild.mobile_tests rebuild.test_integration
```

Use a complete binary or ASCII **world-frame STL in metres, Z up**, already placed in the hangar. No pose or object-specific scale is fitted. Limit 32 MiB per upload. MuJoCo's STL importer also limits mesh complexity. A rejected mesh or registration failure is reported. The loopback server accepts one acquisition at a time. Upload temporaries are removed on completion or error. Outputs persist locally. Full-grid admission budgets one raster, the navigation indexes, a disk-dependent allowance for records and merged XYZ, and a 4 GiB safety margin. Historical small profiles retain their separate checks. Display data is capped at 350,000 fixed and 150,000 mobile points. The downloaded PLY is unaffected. The budget is an estimate and cannot prevent unrelated processes from consuming space.

Both interactive clients use a fresh Python worker per scan to release native allocations. Press V in Pygame to cycle 1×, 4× and 16× playback. To refresh only the recorded motion in a separate local job, supply the identical scene STL, the directory of a prior fixed scan and a fresh output path on the same volume. The caller must confirm the scene is unchanged. The refresh hard-links the read-only-by-convention PLY, run log and station evidence files. Never edit these in place. Normal uploads always reacquire the scan.

```powershell
.venv-rebuild\Scripts\python.exe -m rebuild.app --scan public\models\b787_10.stl --refresh-from .rebuild-runs\d9e2d7550917661292056c65 --out .rebuild-runs\motion-check
```

| Profile | Angular sampling at each station | Purpose |
|---|---|---|
| 1/1 · default | 40960 × 17067 | Full native Focus acquisition |
| 1/1 · trial-p40 | 80555 × 32446 | Leica 0.8 mm at 10 m engineering trial, inferred row phase and seam |
| preview · historical | 1/32 sampled every fourth row and column | Quick integration check |
| medium | 1/32 sampled every other row and column | Intermediate compute check |
| 1/32 | 1280 × 533 | Native grid |
| 1/20 | 2048 × 853 | Native grid |
| 1/16 | 2560 × 1067 | Historical development baseline |

Preview and medium are software reductions. Native means full angular grid for that setting. All settings still have open sensor fidelity issues. Keep one profile fixed across comparisons. Do not select a profile based on object identity at test time.

### P40 acquisition and local evidence exports

The [head-only P40 survey](http://127.0.0.1:5186/?run=8ec5d20dd8a045e65e8d954b) reached [90.2681% at 3 mm and 99.8960% at 100 mm](../analysis/history/20261217-034429-094123-dual-pipeline-8ec5d20dd8a045e65e8d954b.json) with 698,730,929 measured points and filtered RMS 1.4551 mm. These figures belong to the fixed sensors before rover fusion. The [same survey plus rover](../analysis/history/20261217-035348-174842-dual-increment-13c1b0b6cf0a5acbd2b1af28.json) reached 90.3332% and 99.9291%. [Replay the head-only trial](http://127.0.0.1:5186/?run=13c1b0b6cf0a5acbd2b1af28&t=68&play=1). The [installation with modeled feet and legs](../research/industrial/p40-gst.md) was acquired independently, including occlusion and support checks. Use the following single command from the root in the configured workspace to run the complete supported system on the supplied world-frame object. The second option starts an alternate local upload service instead of a batch scan. Use only one acquisition worker at a time on a small machine.

```powershell
$env:OPENBLAS_NUM_THREADS="1"
$env:GRAYMATTER_CUDA_BUFFERS="2"
.venv-rebuild/Scripts/python.exe -B -m rebuild.app --scan public/models/b787_10.stl --layout trial-p40-gst --profile 1/1
# To launch the interface separately
.venv-rebuild/Scripts/python.exe -B -m rebuild.app --web --layout trial-p40-gst
```

Use the printed run directory with `--replay` in Pygame or its 24-character name in `http://127.0.0.1:5186/?run=ID` when the local server is available. The server binds only to loopback. **Export run ZIP64** streams all observations, the three PLY files, camera archive, depth exposures, route and logs without a second disk copy on the server. It excludes the scene mesh and offline scoring. Save to a drive with enough space for the entire archive and a separate extraction if needed. Replay requires the matching local software and hardware assets. The installed workspace uses F: for larger runs, temporary uploads, Warp and CUDA caches. The `GRAYMATTER_OTHER_RESERVE_GIB` variable increases the standard 4 GiB reserve for concurrent jobs. The two-buffer setting changes only execution order and transfer scheduling within ordered tiles.

The [actual P40 beam configuration](../research/industrial/p40-used.json) uses manufacturer timing for parallel heads. Sequential acquisition time is the estimated 3,246 s scan plus the measured MuJoCo rover elapsed time. Startup, networking, queueing and postprocessing are excluded. Preserve the unknowns for overhead, installed pack capacity, load curve and recharging. No second scan, battery swaps or recharge modeled. The [mobile reference](mobile_config.json) supplies a 12 h upper runtime limit only. The rover view distinguishes the blue 240° navigation field and the violet outer edges of the 270° S300 acquisition field. D435 depth uses all 1280 × 720 pixels at settled poses. The 360-pixel-high optical movie is display only. Four wheel angles follow the logged joint values with a planar body motion model. No arm or pretended tilt mechanism is fitted.

### Engineering trials

The [upright Focus run](http://127.0.0.1:5186/?run=2c3ead350e712ec8ec80728c&t=68&camera=large&play=1) reached [64.0236% at 3 mm and 99.9133% at 100 mm](../analysis/history/20261217-032822-303276-dual-increment-2c3ead350e712ec8ec80728c.json). The [audit](../.rebuild-runs/2c3ead350e712ec8ec80728c/bundle-check.json) verified 185,353,252 merged points and 5,596 onboard images. The [desktop view](../.rebuild-runs/2c3ead350e712ec8ec80728c/desktop.png) distinguishes the unconfirmed hull stop from contact events. The registration correction exceeded the motion bound. The mobile points in this particular replay use odometry. Later registration studies did not change it.

To reproduce the [separate P40 engineering setup](native_notes.md), choose an unused output directory on the native data volume and use the following commands. The [commercial kit evidence](../research/industrial/p40-used.json) leaves the exported raster, support geometry, deployment and timing assumptions open. Use fresh directories, and keep a completed fixed stage immutable.

```powershell
$env:OPENBLAS_NUM_THREADS="1"
$py=".venv-rebuild/Scripts/python.exe"
& $py -m rebuild.app --scan public/models/b787_10.stl --layout trial-p40 --profile 1/1 --fixed-only --out F:/GrayMatter-runs/p40-fixed-new
& $py -m rebuild.app --scan public/models/b787_10.stl --profile 1/1 --resume-stage F:/GrayMatter-runs/p40-fixed-new --out F:/GrayMatter-runs/p40-drive-new
& $py -m rebuild.app --replay F:/GrayMatter-runs/p40-drive-new
```

Omit `--fixed-only` for a single automatic run through rover execution. Select `--layout trial-p40` when starting a local web or desktop process to use this engineering installation for new runs. Replay selects its head mesh and field of view from the saved product name. [Station receipts](native_watch.py) are optional read-only progress checks on the new streamed format. Final evidence is the fixed-stage manifest plus the complete run log, measured ray records and PLY.

### Reproduce the staged capture and audits

For a split run, leave the object file unchanged across both commands. All measurement files stay on one NTFS volume. The second command checks the input fingerprint and all fixed hashes before linking the sealed observations. It runs a new autonomous drive. Choose unique folder names and leave both existing runs intact. For an ordinary run the single command above does both phases without the intermediate pause.

```powershell
$py='.venv-rebuild/Scripts/python.exe'
$env:OPENBLAS_NUM_THREADS='1'
$env:GRAYMATTER_CUDA_BUFFERS='2'
$fixed='F:/GrayMatter-runs/fresh-gst-fixed'
$drive='F:/GrayMatter-runs/fresh-gst-drive'
& $py -B -m rebuild.app --scan public/models/b787_10.stl --layout trial-p40-gst --profile 1/1 --fixed-only --out $fixed
& $py -B -m rebuild.app --scan public/models/b787_10.stl --layout trial-p40-gst --profile 1/1 --resume-stage $fixed --out $drive
& $py -B -m rebuild.verify_replay $drive
& $py -B -m rebuild.verify_bundle $drive
& $py -B -m rebuild.app --replay $drive --view rover --at 68
```

[Playback verification](verify_replay.py) checks aim rows against measured XYZ, route and observation clocks, all four wheel channels, paired S300 angular counts, full D435 frames and fixed versus mobile seat matching. [Evidence verification](verify_bundle.py) independently reconstructs the point coordinates from saved rays and estimated poses, confirms PLY concatenation and decodes the saved camera sequence. These checks do not measure surface coverage. For a new web-accessible job use the server or let the CLI auto-generate its 24-character ID by omitting `--out`.

## Measurement boundary

[Physics](engine_scene.py) loads scene meshes and simulates noisy ranges. [Registration](engine_registration.py) estimates poses from measured planes. [Acquisition](engine.py) rejects building returns with the hangar map and estimated fixture positions. Every retained point is a transformed range observation. The [full-grid verifier](verify_bundle.py) reconstructs the measured XYZ rows from NPZ axes, individual ray records and estimated poses without the uploaded mesh. [Planning](mobile.py) receives only the PLY path and output directory. [Free-space checks](mobile_clearance.py) use measured beam traversal. A separate [execution stage](mobile_physics.py) loads the object for physics, simulates proximity observations and follows the supported portion using noisy odometry. True playback poses are excluded from planning and point generation.

Amber indicates proposed travel, blue executed travel and mint measured returns. Fixed FOV guides have 1 m radius for legibility. Station close views include a sample of measured rays. Red contact markers refer to logged parts and event time. Unconfirmed hull stops are separate from confirmed contact. No fiducials are used. Placement collisions yield a stopped report without a downloadable cloud. A navigation hold preserves the fixed cloud. In full-pitch mobile runs, a settled D435 exposure supplies both planning updates and registration. The replay video is display only. See the onboard workflow below. The displayed time axis is the mobile trace. Processing wall time, estimated sample budget and scan acquisition time are distinct. The P40 time is an estimate. Complete acquisition time including overhead is unknown.

## Onboard workflow · 2026-12-17

On [localhost](http://127.0.0.1:5186/), choose **1/1** and **Run supplied 787**. Keep the returned job URL open. **Standby** means the fixed survey or staging is underway. The large **LIVE** panel automatically displays fresh MuJoCo renders from the mounted optical viewpoint. **Inset** uncovers the route and estimated position. **Camera** hides or restores the view. A stale frame is marked **Last frame**. When the run ends, **Replay** shows the timestamped archive. Press **Play** or drag the timeline to follow the recorded rover and route decisions at 1×, 4× or 16×. In Pygame, **B** cycles camera inset, large view and hidden. Left and Right seek one second. Use `--at 48` with `--replay` to open at 48 simulated seconds. Pink points come from the mobile scan.

The camera is a display-only rendering of simulated materials. Its images are not depth measurements, real-world RGB video or an input to the planner. Live polling can skip frames. The archive uses the simulation clock. The web client reads only published frame filenames, never the physics object mesh. The live white dot uses noisy odometry. The saved blue track depicts executed motion for inspection. Amber dashes show the initial proposal and the solid amber segment tracks the active decision. **Run details** gives the reason and outcome of each route decision. Click its timestamp to jump to that decision. Append `&t=48&camera=large&play=1` to a saved job URL to open a large replay at 48 seconds.

The [runner](runner.py) keeps the fixed scan and saves the first plan as `proposal.json`. [Mobile exploration](mobile_explore.py) uses measurement updates. [Mobile acquisition](mobile_scan.py) writes `mobile.ply`, `mobile_evidence.npz`, `fusion.json` and the combined `merged.ply`. The main download is the combined PLY when present. Fixed and mobile observations remain separately downloadable. The runner checks counts, hashes, finite coordinates and archive timing. Registration quality and coverage require independent tests. A navigation hold can produce zero mobile points and no frames. Historical jobs still offer their fixed-only download. No new physical hardware is approved by this integration.

Run `.venv-rebuild\Scripts\python.exe -m rebuild.verify_bundle .rebuild-runs\JOB_KEY` for a read-only check on a completed fusion run. It reconstructs every fixed point from measured rays and estimated transforms, deprojects the stored mobile pixels with the saved estimated poses, checks merged order and decodes all onboard JPEGs. It never reads the aircraft mesh or computes coverage. Run `.venv-rebuild\Scripts\python.exe -m unittest -v rebuild.mobile_scan_tests rebuild.test_robot_camera rebuild.test_integration` for the additional checks.

## Full native runs

The 1/1 full-dome profile is the current acquisition mode. Earlier reduced settings and 1/16 jobs are historical engineering records. The default nine-head installation includes an unverified inverted mount. For the upright 16-head engineering setup, launch `.venv-rebuild\Scripts\python.exe -m rebuild.app --web --layout trial-dense16` or use the same option on a new desktop run. This selects an installation before loading an STL. It reserves four mobile sensor slots and omits retired S10. All layouts have open mechanical and safety checks.

[Full nine-head report](../.rebuild-runs/949c5de52cf0bf7d56d33eff/summary.json) · [Pygame](../.rebuild-runs/949c5de52cf0bf7d56d33eff/desktop.png) · [Web camera](http://127.0.0.1:5186/?run=949c5de52cf0bf7d56d33eff&t=68&camera=large&play=1) · [Evidence audit](../.rebuild-runs/949c5de52cf0bf7d56d33eff/bundle-check.json) · [Tests](../.rebuild-runs/native-integration-tests.txt)

[Offline scoring](../analysis/history/20261217-031620-658277-dual-increment-949c5de52cf0bf7d56d33eff.json) measured 66.7967% fixed and 66.9012% combined at 3 mm. At 100 mm the corresponding results were 99.4383% and 99.4582%. The robot contributed 742,189 measured points at 11 settled views and increased coverage by 0.1045 and 0.0199 percentage points respectively. It visited 9 of 23 goals in 299.8 simulated seconds before the desktop budget stopped the search. This is an incomplete scan.

For staged development use `--fixed-only` on a fresh 1/1 scan. The stage seals all NPZ, ray records, support mask, run log and fixed PLY. Resume with the same STL, `--profile 1/1 --resume-stage ABSOLUTE_STAGE_DIRECTORY` or the web header `X-Fixed-Stage` containing the 24-character ID alongside `X-Profile: 1/1`. The worker checks hashes and fixture identifiers, and links immutable fixed files into a fresh output directory on the same data volume. An existing installation can be reused only if the physical scene and its fixtures are unchanged. See [measured performance, storage, repeat experiments and limits](native_notes.md).

## Verified 1/16 run

2026-12-17 · [Onboard replay](http://127.0.0.1:5186/?run=155f69121819805c84df91cf&t=68&camera=large&play=1) · [3D scene](http://127.0.0.1:5186/?run=155f69121819805c84df91cf) · [Pygame snapshot](../.rebuild-runs/155f69121819805c84df91cf/desktop.png) · [Run report](../.rebuild-runs/155f69121819805c84df91cf/summary.json)

[Independent paired measurement](../analysis/history/20261217-025628-775347-mobile-pair-155f69121819805c84df91cf.json) found **0.8271% coverage within 3 mm** for the full 787, up 0.5882 percentage points from the prior 1/32 merged run. The fixed-only gain from 1/32 to 1/16 was 0.5993 percentage points. The mobile scan added 111 hits on the same 1,000,000 area samples, seed 42, for a 0.0111 percentage point increase within the 1/16 run. The merged 95% Wilson interval is 0.8095–0.8450% for sampling uncertainty only.

| 1/16 download | Points | Whole object at 3 mm | Filtered point-to-mesh RMS | Excluded beyond 100 mm |
|---|---:|---:|---:|---:|
| [Fixed](../.rebuild-runs/155f69121819805c84df91cf/scan.ply) | 827,949 | 0.8160% | 1.7295 mm | 0 |
| [Merged](../.rebuild-runs/155f69121819805c84df91cf/merged.ply) | 908,358 | 0.8271% | 5.2818 mm | 22 |

The [rover](../.rebuild-runs/155f69121819805c84df91cf/mobile.json) visited three of three goals over 45.65 m in 189.3 simulated seconds. The planner selected alternative approaches for goals two and three. All three inspections obtained nearby depth on the first attempt. No contacts or unconfirmed hull stops were logged. The fixed acquisition took 202.359 s of processing and the resumed stage took 101.188 s. Total wall processing was 303.547 s excluding the gap, with no claim about physical time to full scan.

The [fusion log](../.rebuild-runs/155f69121819805c84df91cf/fusion.json) reports 191 exposures and 80,409 retained [mobile points](../.rebuild-runs/155f69121819805c84df91cf/mobile.ply) from 112,101 foreground readings. The accepted joint pose fit lowered the held-out alignment residual from 73.62 to 66.18 mm over 2,376 checks. That diagnostic does not establish millimetre registration. Merged RMS decreased from the previous 12.9946 mm but the route, point selection and proportion of high-precision fixed measurements all changed. The new cloud remains less precise than the fixed cloud alone.

The [audit](../.rebuild-runs/155f69121819805c84df91cf/bundle-check.json) verified all eleven unchanged fixed inputs, mobile selection and rejection codes, reconstructed coordinates, merged order, 947 JPEGs and 24 downloads. [Live stream checks](../.rebuild-runs/155f69121819805c84df91cf/http-check.json) saw 70 distinct frames during motion. [Three small tests](../.rebuild-runs/155f69121819805c84df91cf/stage-tests.txt) verified rejection mapping, staging and fixed-only compatibility. See [resolution differences and reproducible staging](#staging-a-fixed-survey--2026-12-17). The launcher loads this run when present, then falls back to the previous recorded jobs.

## Native exploration demo

2026-12-17 · [Replay on localhost](http://127.0.0.1:5186/?run=9df44b140669ff42fb2dad1a) · [Play onboard at 48 s](http://127.0.0.1:5186/?run=9df44b140669ff42fb2dad1a&t=48&camera=large&play=1) · [Pygame at the same instant](../.rebuild-runs/9df44b140669ff42fb2dad1a/desktop.png) · [Summary](../.rebuild-runs/9df44b140669ff42fb2dad1a/summary.json)

The fresh nine-station 787 acquisition at native 1/32 reproduced the historical fixed PLY byte for byte, including its 206,359 observations. This preserves the 0.2167% whole-object baseline within 3 mm described below. [Fixed](../.rebuild-runs/9df44b140669ff42fb2dad1a/scan.ply), [mobile](../.rebuild-runs/9df44b140669ff42fb2dad1a/mobile.ply) and [merged](../.rebuild-runs/9df44b140669ff42fb2dad1a/merged.ply) contain 206,359, 201,117 and 407,476 points. The [independent paired evaluation](../analysis/history/20261217-024641-245202-mobile-pair-9df44b140669ff42fb2dad1a.json) found **0.2389% whole-object coverage within 3 mm, up 0.0222 percentage points**. It counted 222 additional hits on the same million area-weighted samples with seed 42. The merged 95% Wilson interval of 0.2295–0.2487% describes sampling uncertainty only. RMS point-to-mesh error rose from 1.7325 to 12.9946 mm after excluding 494 merged points beyond 100 mm. The mobile acquisition modestly improves coverage while worsening precision. The offline measurement stays separate from the runner.

The [mobile trace](../.rebuild-runs/9df44b140669ff42fb2dad1a/mobile.json) recorded six decisions and three visited targets over 62.52 m and 265.3 simulated seconds. Two initial observations lacked depth near the aim and prompted alternative bearings at 105.2 and 174.0 seconds. An obstacle on approach to the third target prompted a new route at 201.3 seconds. The bounded search finished without a logged collision or hull stop. The [fusion record](../.rebuild-runs/9df44b140669ff42fb2dad1a/fusion.json) has 268 depth exposures with five dense inspections. The run took 215.219 seconds of wall time. The fixed scanner acquisition duration is unknown.

The [evidence audit](../.rebuild-runs/9df44b140669ff42fb2dad1a/bundle-check.json) reconstructed all points from saved observations, verified merged order, decoded all 1,329 [camera frames](../.rebuild-runs/9df44b140669ff42fb2dad1a/camera/index.json) and checked 24 files against the loopback service. A separate [one-second HTTP probe](../.rebuild-runs/9df44b140669ff42fb2dad1a/http-check.json) observed 128 distinct frames during execution. The worker loaded Intel's OpenGL driver and a local MuJoCo context reported Iris Xe Graphics. Rendering used the existing OpenGL stack. No CUDA processing or GPU speed comparison. The [sensor notes](mobile_scan_notes.md) describe unverified error assumptions. Neither point counts nor rendered imagery establish accuracy.

## Verified demo

The following is the historical fixed-only baseline with motion playback, before the onboard workflow.

2026-12-17 · [Open the saved 787 report](http://127.0.0.1:5186/?run=dd19254eb74e2d17ecd830d5) with the server running. [Pygame overview](../.rebuild-runs/demo.png) · [Rover view](../.rebuild-runs/demo-rover.png) · [Test results](../.rebuild-runs/validation.txt)

[PLY](../.rebuild-runs/dd19254eb74e2d17ecd830d5/scan.ply) · [Fixed scan](../.rebuild-runs/dd19254eb74e2d17ecd830d5/run.json) · [Mobile execution](../.rebuild-runs/dd19254eb74e2d17ecd830d5/mobile.json) · [Measurement evidence](../.rebuild-runs/dd19254eb74e2d17ecd830d5/evidence/) · [Refresh record](../.rebuild-runs/dd19254eb74e2d17ecd830d5/summary.json)

**Whole-object 787 surface coverage within 3 mm was estimated at 0.2167% for this native 1/32 replay.** The [offline evaluation](../.rebuild-runs/engine-787-real-01/whole-3mm.json) recorded 2,167 hits among 1,000,000 area-weighted samples with seed 42. The 95% Wilson interval of 0.2078–0.2260% describes sampling uncertainty only. The point-to-mesh RMS was 1.7325 mm with 206,359 points accepted and zero dropped at the 100 mm cutoff. RMS measures error at recorded points and does not establish surface completeness.

On 2026-12-17 the [evaluated cloud](../.rebuild-runs/engine-787-real-01/scan.ply) and [final demo cloud](../.rebuild-runs/dd19254eb74e2d17ecd830d5/scan.ply) both matched the SHA-256 recorded in the [archived evaluation](../analysis/history/20261217-021527-946391-engine-787-real-01.json), `8bcc08739c06dce246fef6aac0a1601dccd9a4d8e7ee0b1f3a35458e81e67b99`. The offline result therefore applies unchanged. No evaluation data enters acquisition, registration or planning.

All 206,359 registered points reconstructed from saved ranges and estimated transforms. The revised mobile check reached three proposed stops in 198.7 simulated seconds over 52.53 m, with zero logged contacts. D435 measurements within 0.2 m of each aim numbered 0, 0 and 81 respectively. No mobile returns entered the PLY, so the coverage change was 0.0000 percentage points. The motion refresh and original acquisition have separate wall times.

The 21 hardware, engine, mobile and integration tests passed. They include upload rejection, actual scan downloads, independent route regeneration, sensor limits, occlusion, registration, evidence reconstruction, motion and contact checks. These checks cover specific cases and cannot establish exhaustive compliance.

## Rule review

2026-12-17 review against [RULES.md](../RULES.md), [FAQ and deliverables](../CHALLENGE.md) and [additional project rules](../AGENTS.md). This records evidence and gaps. No submission certification is implied.

| Rule | Implemented or checked | Remaining limits |
|---|---|---|
| 1 | [Focus Premium 200](sensors.json), [legacy P40 kit](../research/industrial/p40-used.json) and [RB-KAIROS](mobile_config.json) references | [Mechanical eligibility gaps](../research/industrial/README.md) include exact installed options, mounts and inverted plate. No arm, mast or invented substitutes |
| 2 | Configured FOV, range, sampling, noise, motion bounds and source links in both configuration files | P40 logical grid, noise, dropout, drive dynamics, acceleration and sensor revisions require validation |
| 3 | Single Focus pack or two P40 packs per head. Time and energy checked. Rover duration and runtime ceiling logged | Charge time and load curves incomplete. No automated recharge or charging cycle |
| 4 | Nine or sixteen fixed heads. Two S300 units, D435 and IMU add four, giving 13 or 20 devices | Confirm delivered bundle and complete inventory |
| 5 | Stationary scanners plus one omnidirectional mobile platform | D435 depth is experimental. No mobile metrology certification |
| 6 | Local Python simulation behind upload and desktop, isolated source package with hash-locked Windows wheels | No hosted link, release repository or 120-hour availability test. Loopback only. Hosting needs isolated workers, limits, storage policy and asset permission |
| 7 | MuJoCo scene, Warp fixed beam queries, saved observations, isolated proposal and point reconstruction tests | Reaudit data flow after every acquisition change |
| 8 | Plane-based registration, estimated poses and noisy wheel odometry | Symmetric environments, drift and incomplete observations remain risks |
| 9 | Binary world XYZ PLY and separate fixed and mobile evidence, estimated-pose fusion | Registration drift and absolute accuracy remain unverified |
| 10 | Autonomous after submission. Unknown space, placement errors or insufficient registration can stop execution | Completion and discovery on arbitrary unseen objects unproven |
| 11 | Object stationary. Contact stops logged. No planned object contact. GST support seats are logged separately | Exhaustive detection remains open |
| 12 | Local source, locked dependencies, tests, measurement evidence | Code review and release licensing pending. No external sharing |
| 13 | [Provisional BOM research](bom.json) and [evidence register](../research/industrial/README.md) | Missing quotes, accessory validation, total and final PDF |
| 14 | AI-assisted development | No organizer credits or services needed |
| 15 | Local open libraries | Resolve distribution rights for every asset separately |
| 16 | Product meshes, articulated wheels, sensor guides, planned and executed paths, contact views | P40 modeled from dimensions, inexact product revisions and mobile envelope, missing supports in earlier layouts, approximate GST dimensions and static scanner internals. No verified full assembly |
| 17 | MuJoCo plus [triangle checks](engine_contacts.py) for concavities, placement stops and mobile contact logs | Historical jobs used discrete checks. New IPC sweeps extend checks between steps. Planar assumptions, incomplete hardware and scene partitions prevent an exhaustive guarantee |

Preserve the historical records in [EXPERIMENTS.md](../EXPERIMENTS.md). No whole-object 3 mm coverage measurement is inferred from point counts, motion or old runs.


## Staging a fixed survey · 2026-12-17

The [historical high-density 787 experiment](../analysis/history/20261216-225222-721280-9-faro-scanners-raised-catwalk-roof-center-targeted-full-resolution.json) measured **62.9424% whole-object coverage within 3 mm**. It used targeted tiles on a [40,960 × 17,067 grid](../public/fixed/raised/refined/roof/results.json) and retained 211,847,151 points. The MuJoCo 1/32 full-dome test used 1,280 × 533 and retained 206,359 fixed points. It reached 0.2167% fixed and 0.2389% with the rover. Both algorithm and sampling changed. A 3 mm proximity requirement leaves gaps between widely spaced observations. Increasing resolution to 1/16 gives 2,560 × 1,067, about four times as many rays per station as 1/32. This test does not recreate the historical refinement.

The following local development commands separate a fixed acquisition from later execution. Normal uploads continue to run the full pipeline automatically. To reproduce, generate a **new** stage ID. Omit the first two commands to resume an existing completed stage and assign its ID to `$stage` instead. Run from the project root with the current loopback service running.

```powershell
$stage = .venv-rebuild\Scripts\python.exe -c "import secrets; print(secrets.token_hex(12))"
.venv-rebuild\Scripts\python.exe -m rebuild.app --scan public\models\b787_10.stl --profile 1/16 --fixed-only --out ".rebuild-runs\$stage"
$job = Invoke-RestMethod http://127.0.0.1:5186/sample -Method POST -ContentType application/octet-stream -Headers @{'X-Profile'='1/16'; 'X-Fixed-Stage'=$stage}
"http://127.0.0.1:5186/?run=$($job.key)"
```

Alternatively, without the server, use `--scan public\models\b787_10.stl --profile 1/16 --resume-stage .rebuild-runs\STAGE_ID`. Use a fresh destination on the same volume. For any other scene use `/scan` with its identical original file as the request body. Before launching motion the service verifies the source fingerprint, requested profile and SHA-256 manifest of eleven fixed outputs. Only `run.json`, `scan.ply` and the nine range evidence files are hard-linked into a new job. Treat them as immutable. The scene fingerprint stays outside the run directory and is used solely by the launch gate. Scoring files never enter the job. The staged report distinguishes fixed processing, resumed processing and their sum, which excludes time waiting between stages. These are wall times. The scanner acquisition duration remains unknown.

The first [1/16 stage](../.rebuild-runs/4ab6deee329266d77b2eee2c/fixed-progress.txt) used a direct guarded `engine.run_scan` call while the repeatable command was added. The source was fingerprinted during that acquisition after checking its modification time predated the stage. No rover process is part of the staged output.


[The fixed 1/16 stage](http://127.0.0.1:5186/?run=4ab6deee329266d77b2eee2c) finished in 202.359 s wall time. All 827,949 [fixed observations](../.rebuild-runs/4ab6deee329266d77b2eee2c/scan.ply) reconstructed from their saved rays. Twelve downloads including the [manifest](../.rebuild-runs/4ab6deee329266d77b2eee2c/fixed-stage.json) matched the local files. The fixed SHA-256 is `2b56b411a13973c6bdc663daa1910880d1aca1901813d18bfa6cef7646fa4fbc`. A stage is kept separate from subsequent executions. Do not treat the fixed-only job as a record of rover motion.


For scale, the approximate separation of neighboring horizontal rays at a 30 m radius on the horizontal plane is `2 × 30 m × sin(π / columns)`. That gives 147.3 mm for 1/32, 73.6 mm for 1/16 and 4.6 mm inside the historical full-resolution tiles. This is a geometric illustration. Real spacing changes with range, elevation and viewing angle, and multiple views can overlap. The coverage radius stays 3 mm in each comparison.

The [resumed 1/16 job](http://127.0.0.1:5186/?run=155f69121819805c84df91cf) used the 1/16 stage above. The resumed worker ran the current [registration and filtering](mobile_scan.py) with a [joint planar fit](mobile_scan_refine.py) against measured fixed points. The run details distinguish held-out alignment residuals from the independent point-to-mesh RMS. `verify_bundle` also checks per-frame selection against raw foreground samples and reconciles the reason codes.

