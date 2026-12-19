# R11 coordinated base + wrist relocalization feasibility — 2026-12-18 Central

**Coverage unchanged.** An actual measured-map screen found two informative, nonparallel predicted wrist views at distinct base positions using existing route and arm planning guards. Conditional base-only point uncertainty 3.82 mm worst-axis std at a 3 m lever, still too large to establish 3 mm registered cloud accuracy. No new movement, capture, GPU, score or production integration. Source models and historical R10 data untouched.

## API and evidence boundaries

Extension [rebuild/r11_pose_rank.py](../../../rebuild/r11_pose_rank.py) `moving_summary(factors, pose_jacobians, base_prior, wheel_sigmas, optical_sigmas, working_lever_m, effective_samples=250)`. Each view has its own estimated base pose datum and a 3×7 Jacobian from common initial base SE(2) plus four persistent wheel gain errors. Shared optical mount and scale uncertainties remain common. Factors are actual measured point/normal rows for executed captures, or explicitly predicted measured-map geometry rows for prospective views. Uses existing stationary weighting/correlation assumptions, fixed-map shared-cell cap, propagated full covariance and posterior by view. No scene geometry imported, no autonomous action or synthetic sensor data. For actual motion, supply Jacobians updated from measured controller wheel increments by existing `OdometryPrior`; the hypothetical `transit()` in [candidate script](base_wrist_candidates.py) is turn-then-translate along *planned* graph edges only and must be replaced by measured increments after execution. No independent pose reset or fake precise odometry. Map-frame uncertainty and additional per-frame joint/hand-eye/systematic error not yet determined. The model is explicitly a conditional screening estimate.

The unit test extends [wrist_rank_unit.py](wrist_rank_unit.py) to verify moving-factor covariance numerically equals stationary covariance when both pose Jacobians represent the same parked base with no wheel contribution. Passed, including prior plane rank, repeat invariance and unknown map gate; 0.66 s CPU. No sensor data mocked.

## Route and motion checks

Source [measured R10 static map](wrist-relocalization.md), `mission.npz` SHA-256 `fa6b462a2f6acd8a00c5d2267c638a7f3f4dde390657491ac4474242b424ef70`, actual first native MR130 scan and accepted estimated pose, recorded base pose/arm encoders. Replayed all 996 paired S300 sweeps chronologically into existing `PatchMission.observe` using the estimated poses (inferred sweep timing from verified single-approach record); zero additional occupied cells. Existing `Mission.safe()` uses observed `clear` and occupied distance transform with original 1.1 m radius; existing Dijkstra graph excludes unsupported cells/corner diagonals. Candidate paths use only this measured-supported connected floor. Current base measured estimate (-15.22348,-1.20005,0.99693 rad). The checked departure from original arm view to established STOW is 1.94 s nominal before existing arm time scaling. The real controller must revalidate local S300, braking, base footprint, full physics steps/continuous collision guards and all arm trajectories while moving. No direct physical collision certification inferred from planning-only paths.

Candidate aims are actual fixed measured patch witnesses, normals from patches with ≥2 fixed station observations. Bounded normal diversity and proximity ranking, real native MR130 FoV/range and estimated viewpoint with normal-aligned or alternate viewing geometry. Coarse observed depth bins reject known nearest measured occlusion, incidence ≥.3, projected witness minimum 30 and 20 distinct cells. Other unknown occlusions can reduce future measurement validity. Candidate noise sensitivity 3 mm, existing modeled per-wheel scale σ=.002, archived first base prior and optical nuisance priors from previous bench. Uses actual product model `Robot.ik`, `Robot.trajectory` against measured `obstacles_near` for each STOW→goal and goal→STOW; no loosened joint, reach, acceleration or clearance limits. Different candidate floor cells have supporting measured free-space connections. A candidate may be rejected despite apparent informative geometry.

| Bounded candidate screen | Aim rows | Projected candidates | Existing IK/clearance planning-passed | Meter-baseline pair paths | Pairs >20° dominant normal difference |
|---|---:|---:|---:|---:|---:|
| 6 m local, normal/focus only | 100 | 44 | 6 | not selected in initial angular-screened run | 0 |
| 8 m local, expanded bearings/focus | 250 | 1,656 | 25 | 390 | 0 |
| 14 m broader graph route, normal + bearing variants and measured horizontal normal aims | 280 | 1,865 | 19 | 60 | 26 |

All are CPU-only. Initial 6 m [receipt](F:/GrayMatter-runs/mobile-energy/gocator-study/base-wrist-candidates.json) SHA `1963840b9a7a9327e458c7925fd819d72335838bfda739cd2bf3c9ffb2674967` (~2.16 s CPU); 8 m [pair receipt](F:/GrayMatter-runs/mobile-energy/gocator-study/base-wrist-candidates-pairs.json) SHA `ce95645b4eb3b8c1696af30b5cd8147fef512f3f356f2b7236f435c0df45c30a` (~10.47 s); earlier 8 m angular-only result preserved. Meter-baseline pair screen requires ≥1 m base separation and connected path, retains angular difference continuously and ranks by uncertainty rather than enforcing arbitrary 20° cut. 8 m best pair 2.60 m path, only 1.64° dominant normals, worst conditional σ10.71 mm; maximum separation 17.06°, 2.45 m path, σ15.53 mm. Wider [receipt](F:/GrayMatter-runs/mobile-energy/gocator-study/base-wrist-candidates-wider.json) SHA `6743c0a55580fd729742485af8968a03c7a13f846ad17e5b71048d684e632425` (13.03 s CPU): 48 top ranked or diverse candidates physically screened, 29 IK unavailable and 19 existing measured-clear product plans. No user data or original artifacts changed. The larger baseline and distinct observed map geometry support stronger conditional estimate, not a guarantee of an actual native capture.

## Best predicted pair, exact measured-map candidate receipt

These coordinates are retrospective outputs of the measured R10 map objective, useful for debugging the bounded research trial and reproducibility. The next actual run must autonomously choose from its own current measured map and revalidate every physical move; no frozen aim or route in the mission algorithm. R11 powered/relocated fixture geometry needs fresh map and independently requalified candidates.

| Item | First candidate | Second candidate |
|---|---|---|
| Fixed measured row ID | 1311833792 | 542788858 |
| Estimated candidate base x,y m; yaw rad | (-3.000,-3.800,-.255413) | (-2.400,-2.800,-.565548) |
| Measured target aim XYZ m | (-.682564,-4.405120,.900447) | (-.709528,-3.872952,.491821) |
| Planned route from old base | 13.277 m (62 graph waypoints) | 13.463 m independently; 1.249 m from first |
| Nominal deploy / stow duration | 6.38 / 6.38 s | 6.20 / 6.20 s |
| Estimated projected measured witnesses | 217 | 196 |
| Normal scatter eigenvalues | [.1153,.4164,.4683] | [.0560,.2224,.7217] |
| Predicted dominant normal | (-.88788,.45299,.08047) | (-.09754,.99289,-.06820) |
| Single new view conditional point std | 4.667 mm | 4.721 mm |

Exact joint vectors radians from measured-clear IK:

```text
First  [-.3442784,-.1900407,1.8293839,-4.9301031,-1.2300505,.4027964]
Second [-.4139174,-.0284317,1.7765934,-4.8516967,-1.1571456,.0658043]
```

Measured graph path between candidates, m: (-3,-3.8), (-3,-3.6), (-3,-3.4), (-2.8,-3.2), (-2.6,-3.0), (-2.4,-2.8). Existing base safe graph checks; new motion only after actual re-sensing and physics clearance. Baseline straight separation 1.166 m, graph 1.249 m, dominant normal angle 57.935°. Candidate 1 and 2 conditional common-base posterior point σ, including original actual frame and persistent wheel/mount states, 4.205 and **3.816 mm**. At final base, x/y/yaw posterior σ 1.930 mm / 1.449 mm / .754 mrad. All conditional on assumed model and actual map accuracy, no simulated true pose. With maximum differing normals another pair achieves 85.53° and 1.20 m graph path, projected 4.769 mm. The best pair reduces conditional uncertainty relative to either single new view, showing informative predicted geometry is reachable farther from the original parked base. Its remaining global uncertainty, optics and other calibration errors exceed the 3 mm goal. No new data or score to quantify coverage.

## Short-test feasibility and handoff

Recommended for Solution Lab: use existing measured fixed-map native archive and navigation snapshot on a fresh identical hardware/fixture engineering run. Start autonomously from launch, perform measured localization and baseline native wrist capture, stow; choose high information next measured base/wrist option, navigate with `Controller.follow` + S300 safety and physical motion guard, deploy/settle/capture and register; stow, replan and choose distinct second informative pose from current measured estimates. Retain accepted or rejected native returns. Recompute shared pose/odometry/hand-eye joint information using actual timestamped measured wheel/joint states, actual measurement correspondences and independently held-out overlaps. Compare conditional covariance and independently evaluated whole-object score after completion, never use scoring or stored candidate coordinates as online inputs. If actual observations lack rank/overlap or uncertainty remains high, withhold affected measurements rather than promote a prediction. Final desired autonomous workflow must apply to arbitrary object STL; no per-object presets.

For the reproduced sequence from old parked state, graph travel ~14.53 m plus turns and braking. Nominal drive cap .35 m/s, current controller .90×cap implies at least ~46.1 s translation for those graph paths, before turns/settle and actual replans. Arm nominal departure + 2×deploy/retract total 27.10 s; at current 1.5 time-scale ~40.65 s. Fresh start-to-end test also needs proper initial base approach and capture. Budget from actual runtime/energy ledger. No GPU benchmark performed.

F: at final recheck 8,813,621,248 bytes free. Existing R10 baseline guard 8 GiB + 116,000,000 = 8,705,934,592 bytes before telemetry/trace. Worst-case two full MR130 2448×2048 depth and pixel-index float32/u32 raw reserves 80,216,064 bytes, leaving just 27,470,592 bytes for telemetry/trace/files and changes in free space. This is marginal but arithmetically admits two frames if no duplicate cloud, full archive or unrelated workload and guard verifies continuously. Three fresh full frames including an initial anchor cost 120,324,096 bytes, exceeding that margin by 12,637,440 bytes before telemetry/trace. Existing compressed raw storage often consumes less, but retain native worst-case planning and never promise storage. A proper fresh three-view reproduction needs more approved storage or a coordinated alternative volume with actual reserve, and no automatic GPU launch. No deletion or overwrite attempted.
