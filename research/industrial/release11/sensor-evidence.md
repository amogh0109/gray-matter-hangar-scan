# R10 stationary sensing evidence and R11 handoff

2026-12-18 Central. Independent offline whole-aircraft comparisons, measured-only planning and physically bounded engineering experiments. No new R11 acquisition or active GPU work. [Detailed research and receipts](../release09/sensor.md), [R11 powered installation](powered-scene.md), [R11 source-specific power evidence](power-evidence.md).

## Verified result and separation of branches

The original 15-head, two-full-native-survey + 369-detail engineering union is **97.6398% within 3 mm and 99.8903% within 100 mm** (976,398 and 998,903 hits on the same one million area-weighted reference samples, seed 42). 1,660,725,101 actual retained measurements, 1,660,724,843 accepted, 258 >100 mm excluded, accepted point-to-mesh RMS 1.023973 mm. All reference assessment is isolated from acquisition and planning. This is a cumulative staged engineering result with unchanged physical fixture geometry. It has not been acquired as a single physically powered autonomous mission and has no fresh R11 score.

| Stationary measured branch | 3 mm whole-object | 100 mm whole-object | 3 mm marginal pp |
|---|---:|---:|---:|
| Two fixed native passes (no adaptive detail) | 94.7283% | 99.8868% | — |
| +4 adaptive native windows | 94.8380% | 99.8868% | +0.1097 |
| +32 (36 cumulative) | 95.7207% | 99.8876% | +0.8827 |
| +57 (93 cumulative) | 96.4962% | 99.8879% | +0.7755 |
| +58 (151 cumulative) | 97.0477% | 99.8892% | +0.5515 |
| +96 (247 cumulative) | 97.3826% | 99.8894% | +0.3349 |
| +122 (369 cumulative) | **97.6398%** | **99.8903%** | +0.2572 |

[369-window independent receipt](../../../analysis/history/20261218-031100-r10-dense-detail02.json), SHA `706991c2f3c3672c1fa9ad8930ff456546500ec490513c26ee065b57b296a509`. [Original exact 369-window evaluation masks](F:/GrayMatter-runs/offline-audit/r09-registration/dense02-hitset.npz), SHA `0a824b6294098a90b53314e00d70e02a8eb0c99ff82589c3bf5bb32c2c2e129b`; sample identity `e3fb185c83a3c90452ee65d8caf7263c0eb44e131d1e7842c64f3ce8123131fe`. [Last actual original-layout acquisition manifest](C:/GrayMatter-runs/r10-dense-detail02/result.json), SHA `978cb9636287519c1b93aa0cdb76bc6cd0b1b54b75bc8d848f5d76f295cd5ff8`. No smaller-window arm is merged into this baseline.

The actual tiny equal-ray experiment used 1,605,632 native rays per arm, same baseline and physical scene, separately frozen measured-only selections, fresh independent noise sequences 8–10, reused identical measured pose calibrations, all 45 intended fixture seats verified. Widths 896 / 448 / 224 columns and rows use the original 80,555×32,446 logical native lattice. The three branches remain independent.

| Conditional arm | Windows | New accepted / total | New RMS mm | Combined 3 mm | Combined 100 mm | Δ tight hits |
|---|---:|---:|---:|---:|---:|---:|
| ~4° | 2 | 955,941 / 955,941 | 1.196783 | 97.6398% | 99.8903% | 0 |
| ~2° | 8 | 1,097,330 / 1,097,330 | 1.358190 | 97.6398% | 99.8903% | 0 |
| ~1° | 32 | 1,250,780 / 1,250,780 | 1.315285 | **97.6477%** | 99.8903% | +79 (+0.0079 pp) |

The conditional 1° arm has 1,661,975,881 combined total, 1,661,975,623 accepted, 258 excluded and 1.024223 mm RMS. This is the highest separate diagnostic, not a licensed production-mode claim. [Frozen equal-ray plan](F:/GrayMatter-runs/offline-audit/r09-registration/aperture-contrast01.json), SHA `71c57a11a8ede5efff4d2275c4aa2272729c78808a17d249bc7414e08b8343e8`; [separate captured-arm manifest](F:/GrayMatter-runs/offline-audit/r09-registration/aperture-capture01/result.json), SHA `62aefe8c29dc40919d21de363a4e53853da5b0dc4f9ba98fcddbfdff6cbe1413`; [independent paired receipt](../../../analysis/history/20261218-032000-r10-aperture-contrast01.json), SHA `c39bc2ec133e4d049c0e76825f62009f4e7df47af4bed1b8fa5738ddaa4920ef`; [separate branch hitset file](F:/GrayMatter-runs/offline-audit/r09-registration/aperture-hitsets01.npz), SHA `7cde085f2fce38a020b8622189e7924df8c6cfb576b55ed508aa211aaf64cb0d`. All actual raw hashes and decoded XYZ independently checked. 6.580 s total computer capture wall, 15.656 s CPU evaluation, 26,671,602 bytes new F evidence only. These tiny samples and varying target allocations do not establish general scanner performance.

## Measured limitations and next autonomous planning direction

The stationary pose/range-calibration perturbation was tested against both native passes, fresh coarse building observations and cross-head measured tangent patches. Max two-pass joint translation adjustment 0.0266 mm, independent coarse wall P90 differences under 0.0014 mm. The 1,024-anchor expanded overlap test had zero eligible corrections and held-out median-of-heads error 0.139→0.146 mm. Existing calibration was retained. [Calibration evidence and tests](../release09/sensor.md).

The updated observed-support recheck covers 1,546 previous target anchors and 1,536 new measured anchors; all 369 adaptive measurements included. In 1,545 resolved matched prior anchors, q90 local nearest-support median / P90 decreased 2.530→2.391 / 3.019→2.827 mm; q90 gaps >3 mm fell 167→81. 615 previous anchors no longer showed an enclosed maximum gap >3 mm, 930 persist, one unresolved. The new cohort yielded only 82 enclosed max and 5 q90 gaps >3 mm; median native neighborhood 756 points with four distinct heads, compared with 403 and two heads for previous targets. These are measured local support counts, not area or regional scores. Unobserved or geometrically ambiguous surfaces are unknown. [Current measured anchors and density recheck](F:/GrayMatter-runs/offline-audit/r09-registration/aperture-contrast01.json).

The latest 122-window gain was 0.002632 pp per million native rays, compared with 0.004355 in the prior fine-patch stage; the best tiny conditional arm gave 0.00492 pp per million, but only 79 new samples. Extrapolating 0.002632 pp/million to >99.6 needs ~745 million further rays, around 930 4° windows; this is arithmetic and does not establish feasible surface access. Candidate saturation is real: 65,497 observed spatial cells were prefiltered, 8,192 actual native neighborhoods were rechecked and only 122 nonredundant 4° windows were selected. Repeating the same measured view geometry has diminishing value.

### R11 planner recommendation (for coordinated future integration)

- Rebuild the measured spatial patch map, independent per-head native-range/estimated-pose registration and occupancy/frontier support from the fresh powered S04 physical installation. Prior scores, reference samples and recorded original angle lists must stay outside the new mission. The one-sweep equal-cost moved S04 mixed-scene diagnostic improved 90.4320→90.9349% at 3 mm and 99.8844→99.8884% at 100 mm (+0.5029/+0.0040 pp), accepted RMS 0.9860→0.9368 mm. Remaining 14 heads need real reacquisition in the changed scene. [Equal-cost verified receipt](../../../analysis/history/20261218-030100-r10-s04-equal-cost.json).
- The existing R11 adaptive planner already imports measured fine-patch prefilter and window selection. Rank physical native angular pitch, estimated incidence, distinct measured source support, empirical residual/pose uncertainty and enclosed measured neighbor-distance tails. Recheck prior targeted cells only after fresh actual data. Maintain separate frontier exploration for unresolved/unknown observations, as a sparse measured plane cannot infer hidden geometry. Keep mobile route/pose/collision safety based on measured support and actual calibrated industrial envelope. [R11 adaptive source](../../../rebuild/r11_adaptive.py).
- Select nonoverlapping rectangles and cluster promising measured patch targets by head and angular proximity. Consider expected *distinct measured-support* benefit per active physical head elapsed time and per powered joule, not only receiver rays. Preserve independent overlaps for registration. Evaluate batch completion time as max of per-head acquisition, seek and scheduling; debit all powered idle and global planning wait. Widen when adjacent target patches amortize per-window overhead; narrow only when supported by the exact firmware and measured timing. Head assignment should account for near/good-incidence observations, not just aggregate projected return density. Replan from successfully accepted measured returns and confidence; stop or redirect when candidate value exhausts, rather than repeat arbitrary geometry. Tight coverage and motion grants cannot depend on evaluation outputs.
- The actual 4°/2°/1° equal-ray arms correspond to modeled head elapsed horizontal time before additional overhead 36.10/36.10/45.13 s; with illustrative 15 s window overhead 51.10/66.10/120.13 s. They involve different per-head distribution and targets, so physical time and point support are distinct metrics from GPU elapsed and actual marginal coverage. The strictly parent-contained sensitivity found 2°/1° hypothetical support per native ray 2.57×/6.55×, but physical horizontal-time gains vanish if additional equal per-window overhead exceeds approximately 14.54/9.80 s (raster lower model 1.10/0.59 s). Obtain measured firmware-native timing before enabling small rectangles in production.

Leica's P40 field manual documents configurable angular boundaries and batch fenced subscans with fixed-distance resolution, including full native 0.8 mm/10 m settings, but does not specify minimum admitted 1°/2° aperture, exact cropped scan-phase semantics or move/settle overhead. The official datasheet documents remote and batch selection. Before using those sizes as real-supported operating modes, verify firmware acceptance, emitted native sample counts and phase, repeated-range noise, actual elapsed acquisition/rewind/seek, and stock scanner power telemetry at the exact setting. No new parts are proposed. [Leica field manual pp.112–126](https://echosurveying.com/docs/Leica_ScanStation_P40_P30_Laser_Scanner_Field_Manual.pdf#page=112), [Leica P40 specification](https://leica-geosystems.com/-/media/files/leicageosystems/products/datasheets/scan/leica%20scanstation%20p30-p40%20ds%20832252%200119%20en%20arch%20bui%20bim%20lr.ashx?hash=11D6D2831CE13BC472FFE32D724DE584&sc_lang=fi-fi#page=2) (accessed 2026-12-18).

## Physical time and power for the 369-window original schedule

Every actual historical native aperture was included, no fabricated duration. [Per-head source-backed arithmetic ledger](F:/GrayMatter-runs/offline-audit/r09-registration/dense02-power.json) and [ledger code](../../../analysis/r10_power_schedule.py). Maximum detail workload is S12, 40 rectangles, 93.512 s area-proportional lower model / 2,091.737 s full-height horizontal allowance (total across 15 heads 790.875 / 18,428.923 head-seconds). All-head speed depends on parallel operation, startup, physical seek, actual firmware and power. Numbers below use measured rectangle dimensions, 3246 s per full-native dome and 58 s coarse survey, no startup or seek for this first simplified grouping.

| Max per-head simplified cost | Elapsed s range | Nominal 60 W Wh | Stress 95 W Wh |
|---|---:|---:|---:|
| 1 full + 1 coarse + cumulative detail | 3,397.512–5,395.737 | 56.625–89.929 | 89.657–142.387 |
| 2 full + 1 coarse + cumulative detail | 6,643.512–8,641.737 | 110.725–144.029 | 175.315–228.046 |

The 171.68 Wh nominal internal pair does not meet the two-full stress case even under the area lower model. Those independent historical runs used separate acquisition opportunities rather than one continuous charge.

### R11 external-only staged budget comparison

The R11 manual profile uses lower external GEB271 248.64 Wh nameplate, assumed 80% usable, 5% protected reserve of usable, so 188.9664 Wh available. Nominal 60 W budget 11,337.984 s, stress 95 W budget 7,160.832 s; manufacturer external typical 27,000 s at unspecified duty, not a constant active-power rating. No internal transfer or recharge credit. R11 startup 60 s, stage overhead 20 s and timing multiplier 2 are explicit engineering assumptions; each stage also includes 58 s coarse calibration × multiplier. [Power model and source caveats](power-evidence.md), [runtime profile](../../../rebuild/r11_power.py).

Applied the R11 stage formula `20 + 2 × (58 + max per-head detail seconds)` to each original historical measured batch (four, 32, 57, 58, 96, 122; split the last into 96+26 to match current R11 logical-stage maximum of 96). Sum adaptive stage estimates 1,158.921 s area / 5,712.505 s horizontal. These inputs are the actual old observed aperture schedule, not a future plan for R11. Startup and one/two domes added below; extra between-stage computational waits, seek and transfers are still excluded.

| R11 replay-of-old-schedule cost model | Total elapsed s | Nominal Wh | Stress Wh | Budget at 60 W / 95 W |
|---|---:|---:|---:|---|
| 1 dome + adaptive, area | 4,464.921 | 74.415 | 117.824 | +6,873.063 s / +2,695.911 s |
| 1 dome + adaptive, horizontal | 9,018.505 | 150.308 | 237.988 | +2,319.479 s / −1,857.673 s |
| 2 domes + adaptive, area | 7,710.921 | 128.515 | 203.483 | +3,627.063 s / −550.089 s |
| 2 domes + adaptive, horizontal | 12,264.505 | 204.408 | 323.647 | −926.521 s / −5,103.673 s |

Positive values are remaining modeled time, negative are budget shortfall. Current nominal two-dome manual R11 admission supports engineering operation under its area-based timing assumptions, not proof of the 369-window schedule or 95 W stress completion. A qualified external power architecture and measured per-fence elapsed time/actual head draw are decisive. Autonomous controller must enforce its fresh measured selection with the active reserve/retention guards, close a safe prefix when exhausted and report actual incomplete coverage. Fresh known physical geometry and measurements must remain separate from all historical unions. R11 storage admission and launcher remain Solution Lab's responsibility. No long run launched, no additional acquisition queued, no files outside project evidence altered. Latest F above 8 GiB floor 224,591,872 bytes after tiny arms; no C raw addition. The user’s >99.6 / ≥99.7 within 3 mm target remains open.