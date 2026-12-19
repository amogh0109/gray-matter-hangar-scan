# R11 continuous profiler and recorded motion — 2026-12-18 Central

Whole-object coverage unchanged by this CPU-only research. No Gocator measurements or simulation were generated. See [wrist hardware qualification](wrist-power.md) and [subsequent stock component and mounting study](gocator-2490-mount.md). The exact 312490A-2-R-01-T candidate is commercially available. The latter study identifies a 2490-specific Pop Link PL-AB11 bracket and nominal matching stock modular chain to ISO50, with full assembly fastening, stiffness, dynamics, thermal/grounding, laser-enable circuit and guaranteed electrical assembly still GAP. This study cannot approve replacing the MR130.

## Native sampling and throughput

| Gocator 2490 catalog specification | Implication |
|---|---|
| 1,920 X/Z sites/profile, 370 Hz full field | 710,400 attempted sites/s, 2.703 ms/profile. Native float32 X/Z alone 5.683 MB/s or 20.46 GB/h; reconstructed XYZ 8.525 MB/s or 30.69 GB/h, with flags, time and other records additional. Preserve complete native observations. |
| 0.35–1.875 m axial envelope, 0.39–2.0 m field width, 0.25–1.1 mm lateral sample interval | Motion across the line provides the second lateral dimension. The subsequent OEM FOV drawing identifies 1.26 m width at 1.15 m and 2 m by 1.736 m. Actual mount-to-calibrated-optical datum and installed calibration are unverified; line's orientation is critical. 0.825 m shorter far reach than MR130. |
| Z repeatability 12 μm; Z linearity ±0.04% of 1.525 m = ±0.61 mm | The 3 mm global requirement needs registration, sampling, surface response and systematic calibration as well. |

Manufacturer sources accessed 2026-12-18: [2490 datasheet pp.1–2](https://lmi3d.com/wp-content/uploads/2020-02/DATASHEET_Gocator_2490_US_WEB.pdf), [current product series](https://lmi3d.com/series/gocator-2400-series/), [OEM RFQ](https://lmi3d.com/contact/). Full-view 370 Hz only. The faster 800 Hz limited-field and 5 kHz modes have different constraints. Whole-product and exact SKU procurement in [wrist-power.md](wrist-power.md); price RFQ, complete assembly unqualified.

| Sweep speed m/s | Transverse pitch mm at 370 Hz | Projected ideal area rate m²/min, 1 m line and 30% overlap | Worst far lateral cell half-diagonal mm (frontal / 60° stretch) |
|---:|---:|---:|---:|
| 0.05 | 0.135 | 2.1 | 0.55 / 1.11 |
| 0.10 | 0.270 | 4.2 | 0.57 / 1.13 |
| 0.15 | 0.405 | 6.3 | 0.59 / 1.17 |
| 0.20 | 0.541 | 8.4 | 0.61 / 1.23 |
| 0.27 | 0.730 | 11.34 | 0.66 / 1.32 |

The ideal calculation assumes a planar continuously visible patch and perpendicular sweep, with lateral 1.1 mm pitch. Range, occlusion, poor reflectance, incidence, reversals, overlap, joint feasibility and settling reduce useful area. At 0.1 m/s even the nominal 0.39 m line only gives 1.638 m²/min. At 2 m width the nominal rate doubles, simultaneously raising lateral pitch and range-dependent pose sensitivity. No inference of total aircraft coverage.

## Recorded encoder and MR130 evidence

Reproduced using [measured-only CPU script](gocator_motion_study.py), R09 archived `motion.json` estimated base pose and noisy arm encoders, official MuJoCo UR12e FK, and accepted raw MR130 native measurements/posterior covariance. No object STL, true robot positions, true joints, reference surface samples or score maps read. Receipt [motion-receipt.json](F:/GrayMatter-runs/mobile-energy/gocator-study/motion-receipt.json), SHA-256 `9ee0f0282553b6383f007a6436f1d020a12591b83cbd9ae1bb19528e6e153ead`, ~8.3 s CPU. Actual first strip and deficiency runs were preserved.

- Five recorded local strip moves, 12.4 s sampled at 0.1 s, travelled 1.483 m at the flange. Median/p95/max flange speed 0.126/0.240/0.269 m/s. Median/p95/max angular speed 0.00739/0.02098/0.02278 rad/s. Sampling at 0.1 s can miss faster transients. Existing MR130 local X/Y cumulative transverse displacement 1.142/0.237 m; line orientation along former optical Y vs X with hypothetical 1 m usable width and 30% overlap yields 0.800 vs 0.166 m² projected strip area. These are orientation sensitivities, with the new profiler optical datum unqualified.
- R09 first four accepted MR130 images had mean projected valid pixel aperture 0.636 m² and total 2.545 m²; 6,097 unique measured wrist 20 mm cells and 4,535 repeat visits. The deficiency run had six accepted images with 0.105 m² mean and total 0.629 m² measured aperture, 4,850 unique cells and 4,786 repeat visits. These are measured projection and internal overlap diagnostics, including repeated surface and the existing registration estimate. At nominal 5.27 s local capture cycle the gross mean area rates are ~0.121 vs ~0.020 m²/s respectively. Gocator at .1 m/s with 1 m usable line and 30% overlap gives ideal 0.070 m²/s. It can potentially improve systematic sparse-strip acquisition when geometry permits, with no guarantee its narrower range can reach those targets.

| Accepted MR130 posterior | First four | Six deficiency captures |
|---|---:|---:|
| Largest position-axis std, median | 4.110 mm | 9.229 mm |
| Largest rotation-axis std, median | 3.023 mrad | 4.107 mrad |
| Full correlated covariance propagated to a hypothetical central vector 1.875 m ahead, largest std, median | 3.933 mm | 9.611 mm |
| Held-out point-to-plane p90, median | 1.607 mm | 2.625 mm |

These are estimator-reported uncertainty and overlap residuals, distinct from external physical pose errors. Small held-out plane residuals coexist with large uncertainty. Better intrinsic sampling alone cannot close that uncertainty; see [pose-anchoring.md](pose-anchoring.md).

## Timestamp and calibration gate

With range up to 1.875 m and line half-width 1.0 m, maximum radial point distance is 2.125 m. A candidate mount lever length remains unknown. For sensitivity only, 0.15 m lever and synchronized measured v and ω from the recorded strips, the point motion bound v+(2.125+.15)|ω| has a p95 of .247 m/s and sampled max .270 m/s. This moves as much as 0.731 mm between 370 Hz profiles. A .3 mm timing allocation thus requires ≤1.11 ms relative timestamp error, or ≤0.94 ms conservatively combining separate observed speed/rotation maxima. A .5 mm allocation gives ≤1.85 ms matched samples. Real exposure midpoint, shutter duration and motion blur also contribute. At .27 m/s a 1 ms exposure gives .27 mm motion. A proposed stringent illustrative global error allocation is .8 mm translation, .7 mm angular displacement over 2.125 m (0.329 mrad/0.0189°), .3 mm timing and the remaining budget for optics/calibration/sample-cell displacement. Actual correlated uncertainties should be propagated and gated using measured confidence rather than merely summed catalog spreads.

[LMI manual 6.6 stamps](https://am.lmi3d.com/downloads/gocator/6.6/15159-6.6.9.2_MANUAL_User_Gocator_Line_Profile_Sensors_EN-US.pdf#page=113) records µs timestamps, frame counters and encoder state. [Raw X/Z uniform-spacing documentation](https://am.lmi3d.com/manuals/gopxl/gopxl-1.0/G2/Content/TheoryOfOperation/Profile_RangeOutput/ResampledAndUniformSpacingProfile.htm), [LMI industrial triggering](https://lmi3d.com/blog/triggering-gocator-in-robotic-inspection-applications/), [LMI encoder compatibility](https://support.lmi3d.com/hc/en-us/articles/17502357866779-Encoder-What-types-are-compatible-with-Gocator-sensors), [UR RTDE](https://docs.universal-robots.com/tutorials/communication-protocol-tutorials/rtde-guide.html) accessed 2026-12-18. RTDE nominal 500 Hz with possible skipped packets and controller timestamp; no common clock guaranteed. Use time triggers and qualified clock offset/drift/exposure-center mapping. Raw joint absolute sensors cannot be directly assumed to provide compatible incremental trigger signals.

## Proposed bounded acquisition and trajectory contract (unimplemented)

1. Select sparse, discontinuous or disagreeing *measured map* patches with supporting neighboring geometry and feasible, unobstructed lines. Align line tangent to surface, sweep across it close to normal incidence, choose candidate 30% overlap and 0.1 m/s while observing hardware/arm/cable constraints. Keep rover parked and anchored during strips; no acquisitions during stow, repositioning or failed clearance check. Select adaptive speed from range-dependent native pitch and measured point velocity. If target is out of reach, replan using measured evidence.
2. Proposed `pose_at(sensor_stamp) → estimated_world_T_optical, covariance, sync_error, valid` from synchronized estimated base pose and noisy measured joint states/hand-eye. Current 5 ms integration and .1 s saved samples cannot establish 370 Hz profiles. Test physics-side event scheduling at 1/740 s, two substeps per 370 Hz acquisition; revalidate servo, contacts and full sweep. Use actual MuJoCo physics rays at each event with qualified physical laser plane, receiver occlusion, calibration and native aperture. No arbitrary world ray substituted for projected/received profile.
3. Proposed per-line packet `frame_id, sensor_stamp, exposure_midpoint, native_xz[1920,2], valid[1920], estimated_world_T_optical, covariance, timing_quality`; turn off uniform spacing so each stored site is raw measured X/Z (no interpolation or synthetic fill). Preserve timestamps and invalid/dropout reasons. Transform only with valid estimated optical poses. Lost timing/overwide covariance requires reanchor or hold.
4. Register blocks of 0.1–0.2 s against independently overlapping P40 and wrist measurements. Fit pose with joint/base priors, measure observability of all translation/rotation modes and held-out anchors; preserve complete raw and reject globally ambiguous strips from merge. No acceptance on plane residual alone. Validate using repeat sweeps in opposite directions over independently surveyed factory calibration targets with varied distances and angle, comparing consistency and uncertainty, and profile-count/clock drift/coverage of native acquisition. Once exact hardware, scene, safety and timestamp gates are cleared, run bounded actual acquisitions to measure whole-object improvement independently. No Gocator acquisition, score, hardware commitments or GPU job here.
