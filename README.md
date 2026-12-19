# Frozen release handoff

> **Post-submission portability update (2026-12-19):** The [portable R11 install and preflight guide](submission/PORTABLE-INSTALL.md) supersedes the original workstation path and dependency setup in the historical handoff below. The separately preserved submitted commit and every earlier run score are unchanged. A full independent fresh acquisition remains unverified.

## Review status

Amogh selected the existing 15-head powered S04 hardware arrangement and stopped additional design/implementation fixes. This final source snapshot is intended for review of the existing system. Solution Lab's final sealed R15 continuation independently assesses 97.2242% whole-object surface coverage within 3 mm and 99.9094% within 100 mm, unchanged from the preceding bounded continuation. The final stage rejected all five new exposures and added no rows, with zero recorded motion events and a guarded relocalization stop. This is a staged engineering union with earlier R11 fixed measurements, distinct calibrated rover restarts and accepted native wrist measurements. See the final run receipt in `submission/FINAL-RUN-RECEIPT.md`.

## Files and entry points

- `rebuild/`: complete existing MuJoCo/Pygame implementation, product models, web client, launch and replay scripts. Historical modules are included for source review. The actual active release is the S04/R15 continuation pipeline.
- `research/industrial/`: manufacturer sources, industrial hardware profiles and engineering inputs required by the pipeline. Only source and small evidence files are included.
- `analysis/`: offline review and scoring source. Keep it entirely outside operational planner/registration/cloud generation; the reference object STL is permitted only in simulator physics and separate offline assessment.
- `submission/`: current BOM PDF and editable source, rule/requirement matrix, sensor evidence index and reproduction/delivery notes.
- `vendor/three/`: browser display assets with their license. Browser rendering is display only.
- `public/challenges/die/die.stl`: synthetic collision regression fixture. No prior cloud or object-specific output included.

The organizer assets are separately provided by its [Environment page](https://gmr-hack-26.vercel.app/environment). Place the unchanged `Hangar_model.stl` at `public/models/Hangar_model.stl`. Optional local reference example `b787_10.stl` belongs in the same directory only for development or offline assessment. The provided hangar and sample are omitted from the reviewer repository pending organizer redistribution permission. Do not fetch or seed old object measurements for an arbitrary judge job.

## Reproduction conditions

The captured environment uses Windows x64, Python 3.11, official MuJoCo 4.2.0, MuJoCo Warp 4.2.0, CUDA-enabled Warp 1.20.1+cu12, and a separate Pygame environment. The frozen source package contains the actual installed version reports and existing release lock. Full runtime currently expects specific drive paths and an isolated GPU environment from earlier engineering. The command examples below reproduce entry-point intent on the existing workstation, subject to its files, storage and GPU. They do not establish a clean independent installation.

`rebuild.r15_runner` is a continuation command and requires the previous native fixed acquisition, reference index, sealed previous wrist runs and a measured support packet. [R15 manual launcher](Run%20R15%20Rover.cmd) documents exact local inputs. A clean arbitrary object must begin with fresh fixed acquisition. `rebuild.r14_manual` provides the existing fresh R14 local path and `rebuild.r10_web --r11` provides the existing powered R11 browser path. They are separate versions, and the frozen R15 continuation has no verified matching fresh-upload path. Do not imply otherwise. The old portable bootstrap documents a prior configuration and is retained for reference only.

For an authorized local run under the existing historical environment, `Run R15 Rover.cmd` launches the sealed continuation. `--check` is a read-only admission mode. The project uses a separate score command after completion. For completed R15 replay, `python -B -m rebuild.r15_replay JOB --port 5212` (from the existing rebuild environment) reads signed receipt bindings and exposes the new wrist PLY; it does not expose an all-stage merged PLY. R11 replay `python -B -m rebuild.r11_stopped_web JOB --port 5207` exposes its earlier sealed merged virtual PLY. Both bind to loopback. See the [evidence index](submission/REPRODUCTION.md) and [submission checklist](submission/CHECKLIST.md).

## Repository and website delivery

The archive is a byte-hashed source snapshot for local staging. It includes exact source and model files without generated point clouds, archives, environments, credentials, or organizer reference objects. The local source inventory checks all listed bytes. No repository has been published, and no hosted service is established. Product CAD distribution rights (including Zivid model files) and the reviewer's source and service access remain to be confirmed. The live link must accept arbitrary uploaded STL, autonomously produce a stitched PLY, show real models/movement/FOV/paths/collisions, retain completion report/log, and remain available 120 hours after submission.

Rule 10 remains open for R15: independent validation of a continuation and replay of a known sample are supporting evidence, but they do not demonstrate arbitrary fresh upload to end-to-end output without user intervention. R11 was interrupted by the operator. R6 and D4/D5 remain open. The hardware documentation contains unresolved exact variants, cost, physical fit and endurance gaps. The release documentation and BOM disclose these gaps; the submission pack cannot establish compliance solely from file presence.
