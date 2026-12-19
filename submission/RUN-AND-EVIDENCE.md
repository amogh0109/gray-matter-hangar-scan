# Final reviewer guide and status

Updated 18 December 2026, Central Time. **VERIFIED / MEASURED** means the recorded artifact or computation was checked. **DOCUMENTED SPECIFICATION** means manufacturer literature. **ESTIMATE** means an engineering or price assumption. **NOT VERIFIED** identifies an open hardware evidence requirement. Other open requirements are described directly.

## Start here

- [Public source repository](https://github.com/amogh0109/gray-matter-hangar-scan), [BOM PDF](Gray-Matter-BOM.pdf), [machine-readable sensor evidence](sensor-config.json), [price evidence and rule gaps](PRICE-AND-RELEASE-NOTE.md).
- [Interactive best recorded scan](https://amogh0109.github.io/gray-matter-hangar-scan/best/) — **VERIFIED / MEASURED**: 97.2242% of the surface within 3 mm; 99.9094% within 100 mm; 1,796,233,454 registered points. The separate independently assessed R11 interrupted run reached 97.1299% and 99.9073%. These are simulator results. The best result combines separately calibrated launches. The final continuation had five rejected captures, none accepted and zero logged motion events. [Receipts](FINAL-RUN-RECEIPT.md).
- The judge access URL is supplied directly in the organizer's submission form. **VERIFIED**: the service accepts input STL files, exposes live progress, and serves the recorded best scan and its full PLY. A new judge STL job has yet to complete autonomously with its own final PLY. The present accepted upload completed 30 fixed passes (1,451,264,392 survey rows), two 96-window follow-up stages, and continued adaptive scanning when checked; it had no terminal mission report or final fresh PLY. The recorded best output is separate from the job result.

## Local source entry point

The active simulation core is `rebuild.r11_runner` (official MuJoCo / MuJoCo Warp, GPU acquisition). The current live host launches an R11 telemetry wrapper around that same core with preinstalled S04, two surveys and nominal external power. See `deployment/judge_gateway.py` and `deployment/rover_telemetry.py` in the public Pages branch. The wrapper adds display traces. It does not select measurement targets. [Runtime versions](runtime-gpu-installed.txt) and [desktop versions](runtime-desktop-installed.txt) record the installed environments; see [reproduction notes](REPRODUCTION.md). Obtain the organizer hangar model through its environment page and place it in `public/models/Hangar_model.stl`; the arbitrary uploaded STL is the object source. Use an existing absolute dedicated output directory with adequate space for large native data sets.

On the configured Windows GPU host, from the repository root, the exact core command and environment are represented by the following Python launcher example. Set the two paths to the intended STL and existing authorized output directory. Keep `--check` for engineering preflight, remove it to request a fresh acquisition. The GPU interpreter and strict CUDA bridge paths are currently resolved by `rebuild/r10_manual.py` on the original host. A clean independent installation, dependency relocation, and successful fresh end-to-end result on another machine have yet to be demonstrated. The installed package lists are recorded evidence of existing versions and do not establish a portable lock.

```python
from pathlib import Path
import subprocess
from rebuild.r10_manual import GPU
from rebuild.r11_storage import runtime_environment

source = Path(r"D:\review-input\object.stl")
output = Path(r"E:\review-output")
job = output / "review-fresh"
env = runtime_environment(output, True)
env.update(GRAYMATTER_R11_MANUAL="1", GRAYMATTER_R11_UPLOAD="1")
subprocess.run([str(GPU), "-B", "-u", "-m", "rebuild.r11_runner",
    "--source", str(source), "--job", str(job), "--output-volume", str(output),
    "--external-only", "--layout", "s04", "--scenario", "nominal",
    "--surveys", "2", "--windows", "4", "--logical-windows", "96",
    "--anchors", "4096", "--check"], env=env, check=True)
```

## Measurement, collision and power evidence

- **DOCUMENTED SPECIFICATION / ESTIMATE:** 15 fixed P40 units, two S300 navigation scanners and one MR130 wrist camera actively modeled. The factory D435 and VN-100 housing references are inactive. The [configuration](sensor-config.json) records exact implemented values, source links, and unverified parameters. S300 casts 541 rays per scanner, applies assumed 30 mm noise and 2% loss, and restricts navigation to the 240-degree mounting window. The real delivered S300 submodel/noise and protective field are **NOT VERIFIED**. P40 native grid timing, installed calibration, exact mobile platform package, electrical harness, and delivered hardware compatibility are **NOT VERIFIED**. MR130 modeled optical and exposure settings have a manufacturer basis and engineering noise assumptions; a calibrated installed unit and qualified mobile 24 V supply are **NOT VERIFIED**.
- **ESTIMATE:** P40 external power modeled at 248.64 Wh nominal, 188.9664 Wh above reserve, 60 W nominal/95 W maximum, 3.5-hour typical off-board charge, no on-mission charging credit. Actual duty endurance, charging behavior, loaded rover power and integrated wrist supply are **NOT VERIFIED**. See `rebuild/r11_power.py`, `rebuild/r11_mobile_energy.py` and linked power evidence in the sensor config.
- **DOCUMENTED SOURCE:** `rebuild/r08_calibration.py` and `rebuild/r08_drive.py` describe measured pose/navigation boundaries; `rebuild/r09_registration.py`, `rebuild/r11_active_localization.py`, `rebuild/r09_sensor.py`, `rebuild/r09_store.py` and `rebuild/r10_export.py` describe measured registration, accepted native rows and PLY export. Physics loads the input mesh for scene sensing and contacts. Separate offline assessment uses reference geometry. Full independent audit of all runtime paths and measured-only pose/registration provenance on an unseen complete job remains incomplete.
- **DOCUMENTED SOURCE:** `rebuild/r08_guard.py` and `rebuild/r08_motion.py` record simulator guard contacts and motion; the live telemetry depicts actual recorded motion. Zero logged motion events in the final continuation was **MEASURED** over that limited continuation. Comprehensive collision detection, display and logging for all parts and a completed fresh replay still require demonstration.
- **ESTIMATE:** known sourced BOM planning subtotal $621,987; exact MR130 quote, final integrated base/arm package and necessary installation hardware prices are **NOT VERIFIED / RFQ**. Full installed total is unknown. The revisited BOM includes all listed modeled and factory-reference devices without double counting.
- **VERIFIED:** service health and download were checked during preparation. The required 120 continuous post-submission hours have yet to elapse. The host owner committed to keeping the workstation powered, signed in, connected and online.

All technical gaps remain open. This guide only records the existing source and evidence. No simulator configuration, run data or measurement has been changed.
