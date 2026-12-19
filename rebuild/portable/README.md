# Hangar Scan Lab · local P40 engineering trial

Windows x64, CPython 3.11 with the Python launcher, OpenGL, CUDA-capable NVIDIA GPU. Tested platform has 6 GiB VRAM and 16 GiB RAM. Use an empty directory on a fast local drive. Allow 36 GB free for one similar 787 run, more for other scenes, downloads or concurrent jobs. Keep system-drive and memory headroom. The application normally stores outputs, caches and uploads under the extracted folder. Release 05 optionally streams a byte-verified merged PLY using a secondary NTFS index or writes a separate physical file. See [split storage and receipt checks](rebuild/portable/DEPLOYMENT.md#split-storage-and-receipt-checks). Never extract over a previous installation.

## Release 07 camera and power trial

For the upgraded full-native GST Safety deployment follow [the envelope procedure](rebuild/portable/DEPLOYMENT.md#envelope-and-power-trial). Select `--depth-noise-profile d435f-envelope-v1`. The packaged [effective D435f settings](rebuild/depth-envelope-v1.json) override only the historical camera assumptions in the hardware annex. The [mission receipt](rebuild/mission_report.py) records the sensor configuration, planner input hashes, registered cloud hash and power accounting. Use G in Pygame to change the next Safety scan or the depth menu in the development viewer. A private service fixes the selection before any upload. Omit the switch and unset both trial environment variables for the legacy model. Replay always reads recorded settings.

## Release 06 hardware files

The [hardware annex](rebuild/portable/HARDWARE.md) resolves the Safety configuration, exact simulation noise and motion assumptions, vendor notices and limitations. Use the [revision 2 BOM and system write-up](output/pdf/gray-matter-gst-bom-2026-12-17-v2.pdf) with the [revision 2 ledger](research/industrial/gst-audit-2026-12-17/cost-ledger-v2.json). The earlier ledger is historical only. Release 06 changed documentation and annex packaging only.

## Private service edition · 17 December 2026

The [deployment guide](rebuild/portable/DEPLOYMENT.md) describes the exact repository inputs, asset notices, background service, recovery and monitoring. Before provisioning in a new extraction, run `py -3.11 -I -B rebuild/portable/check_package.py --pristine`. Use `private.cmd` for private background jobs. The separate development viewer `web.cmd` has no private link enforcement. Keep it on loopback.

The Safety energy preflight distinguishes known failures from missing evidence. One engineering simulation may run with an unverified energy state. An engineering result never authorizes physical dispatch or charging. The viewer links each completed full Safety run's energy report. See the [energy configuration](rebuild/energy_config.json), [P40 batteries and charging](research/industrial/p40-safety-2026-12-17/p40-energy.json) and [hardware evidence](research/industrial/p40-safety-2026-12-17/p40-control.json).

The [commissioning template](rebuild/energy_evidence_template.json) has no approved data. The shipped configuration keeps the physical dispatch hold. Run `python -B -m unittest rebuild.energy_evidence_tests rebuild.test_split_storage` in the installed environment for bounded checks.

For a fresh private stream deployment read [release 05 setup](rebuild/portable/DEPLOYMENT.md#verified-stream-mode). The output download and ZIP contain the same full binary PLY. Only physical mode keeps a duplicate merged data file on the host.

## Version for subsequent runs

Release 02 follows the recorded hardware profile when writing motion captions for sensing, inspection and registration. The regression checks cover both camera labels and rejection code 5 during read-only replay. The original release 01 upload and its measurements are separate. Its structured camera metadata is authoritative where an older descriptive string says D435. No new survey results are attributed to this package.

## Setup

Obtain the unchanged hangar and optional sample from the [organizer environment](https://gmr-hack-26.vercel.app/environment). Place the files beside this README and open PowerShell here. No scanner model downloads or Node installation are needed. The installer checks package hashes and the organizer input hashes, creates an isolated environment and installs locked Python wheels. For offline installation add `--wheels path/to/wheels` with the exact Windows wheels specified in `rebuild/portable/win311.lock`. Omit `--sample` when only uploading your own objects.

```powershell
py -3.11 -I -B rebuild/portable/bootstrap.py install --hangar Hangar_model.stl --sample b787_10.stl
py -3.11 -I -B rebuild/portable/bootstrap.py smoke
.\web.cmd
```

New package uploads use **RB-KAIROS Safety with D435f** by default. The profile is a pre-run hardware choice for all objects. The web selector or M in Pygame changes the next run. For CLI comparison use `--mobile-profile rbkairos-reference-d435`. Older runs without a profile retain their original D435 designation. The [itemized hardware reference](research/industrial/gst-audit-2026-12-17/safety-sensors-v2.json) identifies the proposed Safety bundle. The effective simulated optical parameters, assumptions and projector exclusions are in each run’s `fusion.json`. A nominal Xacro transform is used pending calibration. See [data flow and isolation limits](rebuild/portable/BOUNDARY.md).

The bounded smoke sends a real collision fixture to the native upload route. It verifies the placement stop before acquisition. A normal upload is a separate, compute-intensive operation. Open [the loopback viewer](http://127.0.0.1:5187/), upload a world-frame STL in metres, Z up, at most 32 MiB. Choose **Start scan** once. The same worker performs acquisition, measured plane registration, planning, exploration, depth fusion and final output checks. Watch the live simulated camera, inspect the report and download the complete merged PLY. The URL contains the run ID. Keep this server local.

Alternatively, for a single unattended full upload with automatic download verification use the command below. It creates a temporary loopback service and prints a fresh run ID. Once complete use web.cmd and open the run on port 5187 with `/?run=ID`. Never run two acquisition workers against the same storage at once.

```powershell
py -3.11 -I -B rebuild/portable/bootstrap.py upload --object b787_10.stl
.\desktop.cmd --replay .rebuild-runs/ID --view rover --at 68
.\.venv\Scripts\python.exe -B -m rebuild.verify_bundle .rebuild-runs/ID
```

Replace ID with the printed identifier. Double-click desktop.cmd for Pygame. Drop an STL to start a new run. Space plays the executed motion. R follows the rover, B changes the camera view, F toggles fields of view, N cycles stations, P toggles paths, X cycles collisions. The web and desktop display use sampled display points only. Full output remains in `merged.ply`. No offline evaluation, object-specific mission or recorded scan is supplied.

## Assets and limitations

- The included `public/challenges/die/die.stl` is the project's synthetic collision test fixture. It does not participate in a normal run. Organizer STLs are excluded. Only the hangar is a planning map. The optional sample is read by scene physics. The installer checks its identity before local provisioning. Neither the test object nor true sensor poses are planning inputs.
- Robotnik model assets are pinned in [sources](rebuild/mobile_assets/sources.json). Original meshes were converted from Collada or partitioned for MuJoCo without replacing geometry. Retain the [description](rebuild/mobile_assets/robotnik_description-LICENSE.txt) and [sensor](rebuild/mobile_assets/robotnik_sensors-LICENSE.txt) notices. Three.js 0.187.0 is included under its [MIT license](vendor/three/LICENSE). P40 and GST models are local dimensioned reconstructions. No FARO GLB is included or required for this layout. Older profiles and tests can require excluded assets.
- The [P40](research/industrial/p40-used.json), [installation](research/industrial/trial-p40-gst.json) and [rover](rebuild/mobile_config.json) describe an engineering test. Logical scan row phase and seam, noise, beam footprint, tripod dimensions, autonomous triggering, actual rover sensor revisions, battery and charge behavior, continuous clearance and fleet availability require validation. No robot arm is fitted. Display video is distinct from the full 1280 × 720 depth measurement.
- Local testing only. Review all dependencies including libigl copyleft components and asset permissions before any distribution. No rights to redistribute organizer files, no public hosting and no claim of satisfying every [challenge rule](RULES.md).
