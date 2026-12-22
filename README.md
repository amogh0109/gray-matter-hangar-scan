# Hangar Scan

A robotics simulation for autonomous 3D scanning of objects in a mapped industrial hangar. Fixed terrestrial LiDAR surveys build a measured map; a mobile manipulator uses that map to select additional inspection views. Calibrated native sensor returns are registered into one world-frame point cloud.

[Explore a recorded scan](https://amogh0109.github.io/gray-matter-hangar-scan/best/) · [Hardware configuration](submission/sensor-config.json) · [Bill of materials](submission/Gray-Matter-BOM.pdf) · [Reproduction notes](submission/PORTABLE-INSTALL.md)

## Architecture

```mermaid
flowchart LR
    A[Hangar and uploaded STL] --> B[MuJoCo scene]
    B --> C[Native LiDAR measurements]
    C --> D[Calibration and measured map]
    D --> E[Autonomous rover and arm planning]
    E --> F[Guarded motion and wrist measurements]
    B --> F
    D --> G[Registered cloud]
    F --> G
    G --> H[Streamed PLY and run logs]
    H --> I[Browser / Pygame replay]
    H --> J[Offline assessment]
    A -. reference for assessment .-> J
```

The fresh acquisition entry point is `rebuild.r11_runner` with the powered S04 layout. It uses official MuJoCo and MuJoCo Warp for simulation and GPU sensing. The planner receives measured returns and estimated poses. Object geometry is confined to simulation and independent post-run assessment. The browser uses vendored Three.js for display, and Pygame provides desktop playback.

## Quick start (Windows)

Requirements: Windows x64, Python 3.11, an NVIDIA CUDA-capable GPU compatible with the pinned runtime, OpenGL for desktop playback, and a dedicated output volume with ample space. Native evidence can occupy many gigabytes, so allow tens of GB of free space. The storage preflight calculates the actual forecast and reserve.

From a clean clone, install the separate GPU and desktop environments:

```powershell
py -3.11 -m venv .venv-gpu
py -3.11 -m venv .venv-desktop
.\.venv-gpu\Scripts\python.exe -m pip install -r submission/runtime-gpu-installed.txt
.\.venv-desktop\Scripts\python.exe -m pip install -r submission/runtime-desktop-installed.txt
$env:GRAYMATTER_GPU_PYTHON = (Resolve-Path .\.venv-gpu\Scripts\python.exe).Path
$env:GRAYMATTER_DESKTOP_PYTHON = (Resolve-Path .\.venv-desktop\Scripts\python.exe).Path
$env:GRAYMATTER_AUDIT_PYTHON = $env:GRAYMATTER_DESKTOP_PYTHON
```

Create `public/models/` and provide the unchanged `Hangar_model.stl` from the [original environment download](https://gmr-hack-26.vercel.app/environment). The organizer models are intentionally omitted from Git. The uploaded object's STL must be placed in world metres, Z up. The small synthetic die is bundled for preflight.

Choose an existing dedicated absolute data directory on a suitable volume, then check admission without acquiring scans:

```powershell
$output = 'E:\gray-matter-output' # Replace with your dedicated directory.
New-Item -ItemType Directory -Force $output | Out-Null
$source = (Resolve-Path public/challenges/die/die.stl).Path
& $env:GRAYMATTER_GPU_PYTHON -B -m rebuild.r11_runner --source $source --output-volume $output --external-only --layout s04 --scenario nominal --surveys 2 --windows 4 --logical-windows 96 --anchors 4096 --check
```

### Launch a scan

For a fresh CLI acquisition, set `$source` to your object STL, run the command below in a terminal and wait for the autonomous worker to finish. It opens desktop and browser replay following successful completion.

```powershell
& $env:GRAYMATTER_DESKTOP_PYTHON -B -m rebuild.r11_manual --source $source --output-volume $output --external-only --layout s04 --scenario nominal --surveys 2 --windows 4 --logical-windows 96 --anchors 4096
```

For browser upload, start the same R11 acquisition pipeline in a loopback service. Use an available port; this command uses `5207`.

```powershell
& $env:GRAYMATTER_DESKTOP_PYTHON -B -m rebuild.r11_manual --web --output-volume $output --external-only --layout s04 --scenario nominal --surveys 2 --windows 4 --logical-windows 96 --anchors 4096
```

Open [localhost:5207](http://127.0.0.1:5207/), upload an STL and start the job. The web client needs no Node installation. See the [portable guide](submission/PORTABLE-INSTALL.md) for environment pins, input hashes and preflight details.

## Results and replay

Each job retains native fixed and wrist measurements, registration evidence, `summary.json`, `progress.log`, `fixed/run.json`, `motion/motion.json` and `motion/fusion.json`. The browser reconstructs and downloads the binary XYZ `merged.ply` in world metres without requiring a second on-disk copy of every point. Keep the native job files accessible for replay and export.

```powershell
$job = '<absolute path to completed job>'
& $env:GRAYMATTER_DESKTOP_PYTHON -B -m rebuild.r10_app $job
& $env:GRAYMATTER_DESKTOP_PYTHON -B -m rebuild.r10_web $job --port 5207
# Optional independent evaluation after acquisition closes:
& $env:GRAYMATTER_AUDIT_PYTHON -B -m analysis.r10_audit $job $source
```

The independent audit reconstructs measured points, verifies recorded hashes and estimates whole-object surface coverage on a deterministic area sample. Use the original input STL as the reference only after the run. The public recorded staged result reaches 97.2242% within 3 mm and 99.9094% within 100 mm. It combines separately initialized runs and has a different execution scope from a fresh upload.

## Repository guide

| Path | Purpose |
| --- | --- |
| `rebuild/` | Native acquisition, scene, calibration, planning, registration, exports and interactive clients |
| `analysis/` | Independent assessment and historical audit utilities |
| `research/industrial/` | Product specifications, model provenance and hardware/installation constraints |
| `submission/` | Portable installation, hardware inventory, measured evidence and supporting requirements |
| `vendor/three/` | Licensed browser display assets |
| `public/` | Synthetic test fixture and model input location |

The modeled installation uses fifteen Leica ScanStation P40 units and a Robotnik RB-KAIROS+ with a UR12e arm and Zivid 2+ MR130. The [sensor configuration](submission/sensor-config.json) and [hardware research](research/industrial/README.md) distinguish documented specifications from engineering assumptions. Physical installation, charging and full fresh independent reproduction have open validation items.

Historical experiments and earlier launchers remain available in the [recorded handoff](submission/FROZEN-RELEASE.md), [experiment log](EXPERIMENTS.md) and [project history](README-project-history.md). The archived R15 continuation launcher [requires sealed prior measurements](Run%20R15%20Rover.cmd). See the [evidence index](submission/RUN-AND-EVIDENCE.md) and [repository cleanup record](submission/REPOSITORY-CLEANUP.md) for release scope and source history.
