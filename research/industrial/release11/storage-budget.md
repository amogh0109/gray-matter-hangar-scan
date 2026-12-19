# R11 retention capacity and additional-volume handoff · 2026-12-18 Central

Coverage unchanged by this work: latest R10 frozen-old-rover **97.6496% / 99.8903%**, not an R11 result. No new scan or GPU/renderer execution, no storage cleanup. [Measured 369-window retention evidence](retention-budget-evidence.json), [capacity implementation](../../../rebuild/r11_storage.py).

## Actual capacity and forecast

All current mounted local volumes verified as C/D/F fixed NTFS; no new external volume is currently mounted. Latest dry preflight free C **17,553,690,624**, D **8,675,659,776**, F **8,814,526,464 bytes**. Keep each 8 GiB floor (8,589,934,592 bytes), including any new volume, and primary extra 500 MB during fixed and rover/map storage. Combined above reserves ≈8.774 GB (decimal units).

| Two native surveys, 369 adaptive-window comparison, 100-view rover comparison | Forecast GB |
|---|---:|
| Base retained compressed ranges, 30 × 220 MB admission estimate | 6.600 |
| Base measured navigation archives, 30 × 43 MB | 1.290 |
| Available after forecast base | 0.884 |
| First four-window allocation, including up to four fresh coarse surveys | 0.379 |
| Available after first allocation | 0.506 |
| Persistent 369 adaptive ranges, measured historical raw count plus 20% growth and 36.00445% encoding estimate | 1.259 |
| Fresh coarse calibration: up to 15 × 43 MB × 4 logical stages | 2.580 |
| Stage plans, provenance and metadata allowance | 0.100 |
| Rover: 100 native frames at largest observed compressed size plus 20%, 384 MiB telemetry, 75 MB log reserve, 41 MB frame working guard and 54 MB trajectory allowance | 1.669 |
| Final map, index, export metadata | 0.200 |
| Next maximum four-tile working guard | 0.107 |
| Total future 369 + 100 after base | 5.914 |
| Additional aggregate above-reserve capacity needed at forecast base | **5.030** |
| Additional primary capacity needed if keeping the current forecast placement | **3.755** |

Observed historical base raw retention 10.372 GB and measured weighted 24.31945% compressed suggest a 2.522 GB encoded base if repeated exactly at the observed ratio. After base navigation, that favorable observed-ratio scenario leaves approximately 4.962 GB above reserves and the comparable future budget remains **~0.952 GB short**. It is an engineering comparison only, not a guaranteed R11 result because the new installation changes scene occlusion and the amount and compressibility of actual returns. The earlier 369 unpowered windows retained 364,238,906 rows, 2.914 GB raw, 0.537 GB total 15 distinct coarse calibration archives and 0.0235 GB metadata. Fresh R11 stage calibration deliberately does not assume the previously reused 15 coarse archives suffice for four logical stages. Actual eight wrist views retained 53.761 MB native archives, mean 6.720 MB, largest 9.133 MB, motion JSON 2.116 MB, navigation NPZ 0.294 MB. A 100-view planning comparison sets a 1.096 GB compressed wrist allowance plus listed safety/log guards. It does not cap mission exposures.

A further 96-window logical comparison adds **0.998 GB** (adaptive records, up to 15 independent coarse archives and stage metadata), plus any incremental rover views. A more expansive **1,000-window / 200-view** comparison requires ~13.85 GB future retention above base, ~12.97 GB additional current aggregate capacity in conservative base case or ~8.89 GB in observed-ratio sensitivity. These are capacity estimates, not window counts claimed sufficient for ≥99.7% coverage. The fresh measured algorithm stops on supported deficiency, route, energy or actual space. A standard materialized merged PLY at 369+100 comparison size would be about 21.416 GB, and 1000+200 about 30.378 GB. Service streams the complete registered PLY from native records with byte ranges and full digest; there is no persistent duplicate PLY. To save a complete local copy, provide a separate destination with the required actual file length above that volume's intended reserve.

## Non-destructive volume choices

The new CLI accepts explicit existing dedicated `--storage-root` directories on additional volumes, verifies physical volume identity, rejects aliasing / same-volume duplicates, preserves explicit floors, and records all authorized roots with actual job/source provenance. `--primary-root` places job metadata, measured coarse calibration, final planning map and rover records on that selected root. `--external-only` confines all new retained run data to explicit roots, leaving old C/D/F data intact. The virtual PLY references recorded encoded native spans on these volumes, so keep attached volumes mounted throughout acquisition, assessment, replay and download. No old evidence copied or moved; existing small interpreter/cache paths remain in their original F environment.

If a newly attached drive is assigned E: (substitute its real letter), create the dedicated directory and dry check. To augment current split, omit `--external-only`; approximately **14 GB free** on the additional volume is the immediate 369+100 forecast minimum including its 8 GiB reserve, assuming new head placement preserves primary capacity. Allow significantly more (e.g. 25 GB free) to run further logical stages when the measured map supports them. To keep all new retained outputs on that drive, an external-only forecast requires **~22.894 GB free for 369+100**, **~30.833 GB free for 1000+200**. A 40 GB free dedicated external volume provides more retention margin; the same actual safeguards are still enforced. These figures exclude separately materializing the entire downloadable PLY.

```powershell
# Create only the explicitly chosen new project directory, after connecting the drive.
New-Item -ItemType Directory -Path 'E:\GrayMatter-runs' -Force
# Check additional split allocation, including the projected 369-window retention budget.
& '.\Run R11 S04 787.cmd' --check --storage-root 'E:\GrayMatter-runs' --primary-root 'E:\GrayMatter-runs'
# Or check a 1000-window/200-view retention comparison on the dedicated external-only drive.
& '.\Run R11 S04 787.cmd' --check --storage-root 'E:\GrayMatter-runs' --primary-root 'E:\GrayMatter-runs' --external-only --budget-windows 1000 --budget-rover-views 200
```

When Amogh decides to actually run, the same command without `--check` is the operator-only fresh start. This phase only ran read-only admission; no full launch. R11 `--check` now reports the explicit initial vs full-comparison capacity shortfall, and returns a nonzero status when initial admission is held. Default all-three-volume capacity and explicit-only C fixture dry checks pass initial admission but visibly warn that the 369+100 budget is not covered. New physical E: is unavailable for actual validation, so the additional path option was tested with authorized existing-root and alias rejection, and specific worker command/loopback fixture. Real C/D/F dynamic tiles were independently tested previously; no new writes outside small notes. Existing R10/R11 historical evidence and replay sessions intact, no deletions. Usable new primary rover phase retains the same 500 MB extra reserve and unchanged physical floors.

## Final explicit output-volume convenience option

`--output-volume` accepts the exact existing dedicated directory and both authorizes that physical volume and makes it primary. The separate `--storage-root` (additional volumes) and `--primary-root` (primary) remain available and can be combined; conflicting primary choices, repeated volume identity, unavailable directory and missing input are rejected before any worker starts. No drive letter is assumed. Final dry check with `--output-volume C:/GrayMatter-runs --external-only` exercised the explicit one-volume mode, and standard C/D/F dry check also passed with capacity warning. A missing `E:/GrayMatter-runs` dry check correctly exited 1 without starting a service or GPU. Three capacity/worker/HTTP host contracts passed. All three current drives remained C/D/F, final C 17,552,097,280 D 8,675,659,776 F 8,813,977,600 bytes; normal dry budget ~0.882 GB after base, ~0.503 GB after first allocation, extra aggregate ~5.032 GB and primary placement shortfall ~3.756 GB for the 369+100 forecast. An attached E: or other new volume was not actually present and no full external acquisition was executed. No active R11 worker, run-request, progress log or new full-job folder found in authorized current roots; GPU idle.

```powershell
# Replace E with the attached drive's actual letter. This is a directory, not a drive root.
New-Item -ItemType Directory -Path 'E:\GrayMatter-runs' -Force
# Recommended split: new drive primary, existing free allocation permitted within unchanged floors.
& '.\Run R11 S04 787.cmd' --check --output-volume 'E:\GrayMatter-runs'
# Manual initiation after the explicit dry result is acceptable:
& '.\Run R11 S04 787.cmd' --output-volume 'E:\GrayMatter-runs'
# Optional dedicated external-only retention, needs more free volume capacity:
& '.\Run R11 S04 787.cmd' --check --output-volume 'E:\GrayMatter-runs' --external-only
```

For split mode approximately 15–20 GB free on the added drive (including its 8 GiB floor) covers the immediate 369+100 modeled shortfall with margin, contingent on actual retention; for external-only use ~23 GB free minimum for that comparison and preferably more. To assess a larger retention allowance use `--budget-windows 1000 --budget-rover-views 200` with `--check`; those budgets are informational and do not tune acquisition per object. The final actual run remains manual and all prior evidence remains untouched.
