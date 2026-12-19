# Portable R11 fresh simulation installation

Post-submission compatibility update, 2026-12-19 UTC. This guide applies to the R11 powered S04 fresh upload/core. The original submitted source at commit `95710db050bdcf74ed35e4adc8e07f449e41f880` and all previous measurement receipts remain historical evidence. The live judge service does not use this isolated checkout.

## Requirements and input

Use Windows x64, Python 3.11, and a CUDA-capable GPU compatible with the NVIDIA Warp CUDA 12 wheel pinned in the GPU runtime list. The separate desktop environment contains Pygame and OpenGL. Provide an existing dedicated absolute output directory on a local volume. The full native measurement admission and per-volume 8 GiB reserve remain enforced. The initial two-survey estimate is approximately 6.6 GB compressed fixed records, 1.29 GB navigation evidence, plus adaptive, rover and output space. A materialized large merged PLY can require more than 20 GB. The actual retained quantities vary with the uploaded object.

Obtain the official hangar STL from the [organizer environment](https://gmr-hack-26.vercel.app/environment) and place it privately at `public/models/Hangar_model.stl`. Expected SHA-256 is `cb89b50e0e96f290c0e971c1e5ae00c18b4b4fd3ed5c4d58014fffac062ab006`, 1,707,884 bytes. The organizer STL is intentionally excluded from Git. Supply a separate arbitrary object STL for scene physics, sensor measurements and collision checks. The bundled synthetic die fixture can be used for preflight. Previous object geometry and offline assessment data must stay outside the planner.

## Install from an independent clone

Run from the repository root in a PowerShell terminal. The two environments can be on any adequately sized drive; adjust the interpreter variables accordingly.

```powershell
py -3.11 -m venv .venv-gpu
py -3.11 -m venv .venv-desktop

.\.venv-gpu\Scripts\python.exe -m pip install -r submission/runtime-gpu-installed.txt
.\.venv-gpu\Scripts\python.exe -m pip check
.\.venv-desktop\Scripts\python.exe -m pip install -r submission/runtime-desktop-installed.txt
.\.venv-desktop\Scripts\python.exe -m pip check

$env:GRAYMATTER_GPU_PYTHON = (Resolve-Path .\.venv-gpu\Scripts\python.exe).Path
$env:GRAYMATTER_DESKTOP_PYTHON = (Resolve-Path .\.venv-desktop\Scripts\python.exe).Path
$env:GRAYMATTER_AUDIT_PYTHON = $env:GRAYMATTER_DESKTOP_PYTHON
```

The GPU list now includes previously omitted `plyfile==1.1.5` and `ipctk==1.6.2`. The Windows cp311 ipctk wheel was downloaded from PyPI and verified to have SHA-256 `169805258f5c1776061208ace73cdb7599586760826ba81a0a9bb71157aac4d7`. To repeat the wheel check, use `python -m pip download --only-binary=:all: --no-deps ipctk==1.6.2 --dest <directory>` and `Get-FileHash`. The exact NVIDIA CUDA wheel is pinned by its release URL and hash in the GPU requirements. Keep the environments separate because their Warp versions differ. Interpreter variables default to the current Python executable when omitted. Set all three when using separate environments. Launchers use the installed dependencies and output-local `r11-runtime` temp/CUDA/Warp caches.

## Read-only preflight

Choose your own dedicated output directory on a disk with enough free space and replace the example below. `--external-only` restricts storage to the explicitly selected paths.

```powershell
$output = 'D:\gray-matter-review-output'
New-Item -ItemType Directory -Force $output | Out-Null
$source = (Resolve-Path public/challenges/die/die.stl).Path

& $env:GRAYMATTER_GPU_PYTHON -B -m rebuild.r11_runner --source $source --output-volume $output --external-only --layout s04 --scenario nominal --surveys 2 --windows 4 --logical-windows 96 --anchors 4096 --check
```

This checks fixture audit receipts, fixed layout, nominal energy admission, input availability and storage without acquisition. For an operator-initiated CLI acquisition replace the synthetic die with your object STL and use the same core arguments through the manual launcher:

```powershell
& $env:GRAYMATTER_DESKTOP_PYTHON -B -m rebuild.r11_manual --source $source --output-volume $output --external-only --layout s04 --scenario nominal --surveys 2 --windows 4 --logical-windows 96 --anchors 4096
```

On successful completion, the GPU worker writes its native evidence, terminal report and merged logical PLY seal in the new job directory. The manual launcher opens the recorded Pygame/browser replay. Optional `--evaluate` invokes independent post-close assessment for local development with the appropriate reference.

For a local browser upload preflight and subsequent loopback service:

```powershell
& $env:GRAYMATTER_DESKTOP_PYTHON -B -m rebuild.r11_manual --web --output-volume $output --external-only --layout s04 --scenario nominal --surveys 2 --windows 4 --check

& $env:GRAYMATTER_DESKTOP_PYTHON -B -m rebuild.r10_web --allow-upload --r11 --port 5207 --output-volume $output --external-only --layout s04 --scenario nominal --surveys 2 --windows 4 --logical-windows 96 --anchors 4096
```

Use an unused local port. Visit `http://127.0.0.1:5207/`, select an STL and start the job. The loopback service is separate from the submitted public judge URL. For a completed R11 job, `python -B -m rebuild.r10_web JOB --port 5207` opens replay/download when its native files remain available.

## Fixture evidence and verification

Both [empty-hangar fixture audit receipts](../research/industrial/release11/audit-receipts/README.md) are included as repository-relative inputs with unchanged original hashes. They establish engineering-equivalent fixture geometry checks. Neither receipt contains object truth or evaluation scores. A fresh job continues to validate the actual scene and derive planning and registration inputs from measurements.

The compatibility changes were tested in a new public GitHub clone using the independent verification GPU and desktop venvs from the previous installation test, with the updated GPU requirements satisfied. Original project/run and live-service locations were blocked from file access in the isolated preflight. CUDA was hidden, so no acquisition or GPU workload started. The supplied organizer hangar and synthetic die passed R11 read-only startup for S04. Both fixture receipts, unchanged 15-head layout, storage configuration without legacy workstation volumes, configured browser worker command, and output-local runtime paths passed. A full fresh acquisition and new independent completed PLY remain unverified in this portability check. The live submitted service was left running. This compatibility-only change does not alter coverage results, registration, fixture count, power or collision gates, or qualify physical deployment.
