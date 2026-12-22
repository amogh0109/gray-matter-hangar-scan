# Repository cleanup and verification

2026-12-22 UTC. Current main at the start of review was [`b737480`](https://github.com/amogh0109/gray-matter-hangar-scan/tree/b73748007d35f6df84e5678fe4b104267524f99c). This cleanup simplifies the source tree and documents the portable entry points. It adds no performance result, hardware change, or new acquisition. All existing measured scores remain bound to their original releases.

## Active dependency boundary

The fresh operator CLI and upload service both launch `rebuild.r11_runner` using the exact existing powered S04 implementation. `rebuild.r11_manual` delegates to the GPU environment, `rebuild.r10_web` provides local upload/replay/download, `rebuild.r10_app` provides Pygame replay, `rebuild.r10_export` reconstructs the registered PLY, and `analysis.r10_audit` independently verifies the sealed output. The shared earlier MuJoCo modules are dependencies of those paths. R15's staged continuation, its replay and related independent audit and R14 source remain present for recorded evidence; they are separate from fresh R11 acquisition.

A conservative AST import traversal including nested imports, named dynamic imports and subprocess module strings, rooted at those entry points, historical continuation/review, portable and BOM tools, reached 149 Python modules. No removed executable legacy module appeared in that closure. Additional path-based checks covered `PoweredScene.identity()` (47 files with the privately provisioned hangar), explicit provider imports, fixture receipts, actual camera calibration, hardware configuration, product-model/attribution assets, browser static routes and vendored Three.js. All retained runtime source, hardware configs, models, dependency lock lists, evidence JSONs, PDFs and licenses remain byte-identical to the original main. The only new runtime-support path is `analysis/history/.gitkeep`, which ensures a clean checkout has the existing independent audit's expected receipt directory.

The published Pages UI is maintained on the separate `gh-pages` branch. Read-only checks of its [`eb646c8`](https://github.com/amogh0109/gray-matter-hangar-scan/tree/eb646c8dd9cb2a2167125eb6a01d53265a9dc561/deployment) revision found `judge_gateway.py` using `rebuild.r10_manual`, `rebuild.r10_web` and `rebuild.r11_storage`; `rover_telemetry.py` using `rebuild.r08_motion` and `rebuild.r11_runner`; and `visual_gateway.py` using `rebuild.display`, `rebuild.r08_compact` and `rebuild.r10_native_store`. All modules remain. Neither Pages nor any judge service/workspace was modified. The host heartbeat was green after the verification.

## Archived paths

Thirty-three obsolete files (4,279 deleted lines) are removed from the current tree. They remain available at the immutable pre-cleanup revision linked above.

- Old custom simulator: eleven executable/config files in `sim/`. Its README remains and points to the original snapshot.
- Previous Vite demo: ten files in `src/`, root `index.html`, `vite.config.js`, `package.json` and `package-lock.json`. The current Python web server serves the retained local Three.js distribution, without Vite or npm.
- Old replay/packaging scripts: `tools/replay.mjs`, `tools/bottom-ply.mjs`, `tools/package_challenges.py` and `tools/mobile-preview.test.mjs`. They depend on the superseded simulator/display or untracked historical outputs.
- Earlier illustrative concept film: `tools/film/{geometry.py,render.py,verify.py}`. The concept documentation remains with an archive link.
- Standalone historical research presentation: `RESEARCH.html`. Research remains in `RESEARCH.md` and `research/industrial/`.

Direct Markdown links from retained historical research and project documents to removed source were redirected to the exact original Git revision. Historical instructions in `sim/README.md`, `tools/film/README.md`, `FIXED.md`, `README-project-history.md`, `rebuild/README.md` and the former GST installation check have an archive notice. Their previous commands apply in the original revision. Historic entries in `EXPERIMENTS.md` stay unchanged, with a new dated correction; the original snapshot resolves earlier source paths. Retained legacy conversion code is model/asset provenance, while earlier official MuJoCo modules/tests and R15 continuation data contracts support archived engineering review. All model licenses and attribution files were retained; the private organizer STL is still ignored by Git. Historical measurement receipts unavailable from main are linked through the existing evidence and public Pages handoff where available.

## Verification from a new relocated E: clone

Used the existing independently installed GPU and desktop Python 3.11 environments on E:, pinned requirements satisfied, temp/cache paths on E:, CUDA hidden. The ignored organizer hangar matched the exact expected SHA-256. All checks below were performed without native scan acquisition or changes to prior releases.

| Check | Result |
| --- | --- |
| Compile all 349 retained Python source files in memory | Passed |
| GPU and desktop `pip check` | Passed |
| Official MuJoCo 4.2.0 tiny model forward | Passed in both environments |
| GPU `PoweredScene.identity()` | All 47 paths resolved; S04 unchanged |
| Synthetic die R11 core `--check` | Passed 15-head S04, two surveys, nominal and explicit E: root |
| Desktop CLI `--check` and R11 browser `--web --check` | Both passed |
| Pygame 2.5.8 hidden display initialization and desktop/replay/export/audit imports | Passed |
| Ephemeral loopback `/`, `/status`, `/r08.js`, `/three.module.js`, `/three.core.js`, `/OrbitControls.js` | All HTTP 200, correct nonempty assets |
| Construct powered browser worker command | Same R11 runner, explicit external volume, output-local temp/cache and CUDA worker environment; command never executed |
| Existing targeted host integration, storage-admission and power tests | 9 passed |
| Existing synthetic independent evaluation tests | 6 passed using documented discovery invocation |
| Full native or full replay of a stored large acquisition | Not executed in this cleanup |

No new acquisition or coverage score was generated. Full independent fresh GPU completion and physical installation compatibility remain open validation items. The original environment and sealed historical data stay intact. The source manifest describes this current tree only; the original emitted source hashes remain in their original release history.
