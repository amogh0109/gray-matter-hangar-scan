# Final R15 continuation result, 2026-12-18

Final engineering run `E:\GrayMatter-runs\r15-final-20261218-1758` terminated normally at the existing measured relocalization attempt budget. Following Amogh's final implementation freeze, no additional simulation or design changes were made.

| Measured quantity | Final independent staged result |
| --- | ---: |
| Whole-object surface within 3 mm | **97.2242%** |
| Whole-object surface within 100 mm | **99.9094%** |
| Matched deterministic full-surface samples / seed | 1,000,000 / 42 |
| Staged union registered points | 1,796,233,454 |
| Final-stage new native wrist exposures / accepted | 5 / 0 |
| Final-stage new registered rows | 0 |
| Final-stage logged motion events | 0 |
| Final-stage modeled rover motion | 390.46 s |
| Final-stage timed rover wall duration | 326.704 s |
| Marginal 3 mm / 100 mm change | 0 / 0 percentage points |

The final independent union is unchanged from the previous R15 short continuation, and consists of R11 fixed native measurements and accepted wrist outputs from separate calibrated R11–R15 rover launches. The final stage attempted five additional captures and accepted none. The 97.2242% result is measured staged evidence; R10's fresh end-to-end autonomous upload condition remains unmet. Do not present the 390.46 s final rover duration, or the sum of separately restarted phases, as time to full scan. The separate operator-interrupted R11 fresh acquisition reached 97.1299% within 3 mm and 99.9073% within 100 mm; [its independently assessed output and 20.45 GB virtual merged PLY](REPRODUCTION.md) remain available separately.

## Receipt bindings

The SHA-256 of each file was checked on the original sealed archive. The manifest, fusion and independent assessment report hashes match the final assessment's internal binding fields. `independent_union_assessment` in the immutable original manifest says `pending`; the separate sealed continuation assessment supplies its completed result.

| Artifact | SHA-256 |
| --- | --- |
| `continuation-assessment.json` | `87982d5abd0c4e6abcdc40763142335781e5f91f3413a031b7a147e1eb6f2765` |
| `continuation-manifest.json` | `c9ee3e65e9bf61d3856a68a61104f58c3279db06819526fe46974d66dc61d623` |
| `motion/fusion.json` | `86594e0baa5b6e0a50f0ed972f77bfc4a6c9d5946fbdeb65cf5fe2d84926fe36` |
| `r15-request.json` | `44e91167bf514f72963a75e8276765006323b3fc1fb864e72b83abdebefadb17` |
| `motion/mission-result.json` | `830170a3d41f7810a4d869f3c38a000bf72f545f9f43078ff8eccf0e8597644f` |
| `motion/motion.json` | `996d0761f0635a107de61081a214f700c5ab019d066c3605dc45ad6f4fe3d48d` |
| `motion/mobile-energy.json` | `d79af59c113f347a5a4cfb96efed0f19abb68e4f4fc1a8b8fdc9aa898287c817` |
| `progress.log` | `7fbacfffa6a66c1cd3fb2bb1f45a60dbecaeaeb5458242388a4a2a86e6c724b3` |
| [Independent receipt](../analysis/history/20261218-180420-794329-r15-next-continuation.json) | `d2a86219546a2cabd4e6866fde7ac373f955f70c71536f02f98166d6e002d0bf` |

The initial frozen archive's [source-binding receipt](E:/GrayMatter-submission/20261218-frozen-review/source-binding-receipt.json) matches all 30 source hashes in the final run request. The native objects, support packet, frame logs and full motion arrays remain in E: original job directories. Copying the compact final receipt does not modify the original archived result. Final new wrist stream has zero points, and its receipt hash is `747d44b4682c94b3267fcff039b651d2daf855a92071291e109e4afb5180e830`; there is no verified, separately materialized all-stage aggregate PLY from this final continuation. The stage's final motion replay can be opened on the original workstation with `.venv-rebuild\Scripts\python.exe -B -m rebuild.r15_replay 'E:\GrayMatter-runs\r15-final-20261218-1758' --port 5213` if that port is available. It is a read-only replay. The prior bounded R15 [replay](http://127.0.0.1:5212/) shows previously accepted wrist observations. The R11 [merged cloud replay](http://127.0.0.1:5207/) represents the earlier interrupted fresh run.
