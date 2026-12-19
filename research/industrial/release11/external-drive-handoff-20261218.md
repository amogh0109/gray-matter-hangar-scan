# R11 external-drive admission and manual browser handoff — 2026-12-18

Whole-object coverage remains **97.6496% within 3 mm / 99.8903% within 100 mm** on the saved R10 staged comparison. No fresh score or acquisition occurred. R11 is now admitted for an operator-launched engineering simulation.

## Verified storage and admission

Windows reported healthy NTFS `E:` (Elements), USB WD Elements 25A2, disk 1 and partition 1, online and writable. Initial free space 1,129,952,980,992 bytes (1,052.35 GiB). The dedicated normal directory `E:\GrayMatter-runs` was created when absent. No unrelated data inspected or modified. External-only mode uses that single verified volume for new retained native acquisition, calibration, planning, wrist, upload and result files. Storage reserve remains 8 GiB plus 500 MB primary working allowance. The [runtime environment](../../../rebuild/r11_storage.py) directs external acquisition/assessment temporary files and Warp/CUDA caches into that project directory's `r11-runtime` subtree. Installed interpreter and libraries remain on their existing volumes. The archive-dependent qualification evidence is only read.

Run this admission check from the repository (does not initiate acquisition):

```powershell
& '.\Run R11 S04 787.cmd' --output-volume 'E:\GrayMatter-runs' --external-only --budget-windows 1000 --budget-rover-views 200 --check
```

Passed twice, including after the external scratch routing integration. S04 preinstalled engineering layout qualification passed (15 powered heads, no physical dispatch qualification). Forecast in decimal GB:

| Quantity | GB |
| --- | ---: |
| Free on E | 1,129.953 |
| Available above fixed reserves | 1,120.863 |
| Two full native fixed surveys (retained plus navigation) | 7.890 |
| 1,000-window / 200-view future evidence, indexes and working allowance | 13.853 |
| Total forecast above reserves | 21.743 |
| Remaining forecast headroom after that comparison workload | 1,099.120 |
| Additional separate materialized merged PLY estimate | 30.378 |

Budget arguments size the comparison; they neither demand a count nor cap autonomy. Actual per-file guards remain active. The alternate external USB's throughput was not benchmarked. Do not disconnect it while a job or export is underway.

## Operator launch and replay

The local-only idle service is **[R11 manual upload](http://127.0.0.1:5207/)**. Click **Run STL** and select [the supplied aircraft](../../../public/models/b787_10.stl) (5,353,784 bytes); file selection submits the job. The service then uses common R11 native CUDA acquisition, measured-only autonomous planning, wrist registration and independent offline assessment after sealing. The output is a fresh `E:\GrayMatter-runs\r11-<server job identifier>` directory. The same page shows saved replay and export after completion. No submission or public hosting. The previous 5202 and 5208 viewers remain separate. Do not start a second CLI job concurrently.

The page startup was verified via direct no-proxy HTTP 200 for HTML, script and local Three.js. `/status` confirmed `ready:false, upload:true, working:false, pending:false`. Windows listener on 127.0.0.1:5207 only. Host-only worker command check verified E-only output and caches, manually authorized CUDA selection, and no job creation or subprocess execution. NVIDIA RTX 3060 Laptop GPU idle on last read-only status check. No GPU acquisition started. On service start only new project runtime directories were created inside E.

## Time and remaining constraints

Archived native baseline took 21.24 minutes in a different scene; the R11 powered baseline host estimate is 25–45 minutes. If eleven logical adaptive stages run, prior 5–10 minute planning/acquisition-stage estimates, rover 8–20 minutes and sealing 4–10 minutes imply roughly **1.5–3 hours** host time before separate independent scoring. External USB performance, actual selected windows, localization and registration holds can change this significantly. There is no measured full-run R11 wall-time result.

The nominal external-only P40 scenario uses OEM 60 W typical and 248.64 Wh lower catalogue pack capacity, with engineering 80% usable and 5% reserve. Two full surveys plus startup consume modeled 6,552 seconds; 4,785.984 seconds nominal remain for adaptive acquisition and powered planning idle, versus 608.832 seconds at 95 W maximum. Maximum modeled nominal fixed powered interval is 11,337.984 seconds. Each stage accounts for repeated coarse calibration, head detail scan duration and observed planning wait. At the initial ledger, single-head window allowance is 584 full-width windows before future stage overhead/idle. Therefore 1,000 selected windows across all heads and 200 wrist views may be storage-supported but cannot be promised under actual per-head energy, route and measurement stops. GKL271 charging uses the documented off-board typical 12,600 s, with no recharge credited in this run. Rover usable load runtime, charge, MR130 accessory supply and mounted calibration remain unverified. Physical dispatch is disabled. The intermediate >99.6% 3 mm target and ultimate ≥99.7% have not been achieved; only this simulation's subsequent sealed independent assessment can quantify fresh coverage.
