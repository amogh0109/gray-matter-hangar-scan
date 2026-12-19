# Post-submission R11 portability verification

Date: 19 December 2026 (UTC). Base public commit `95710db050bdcf74ed35e4adc8e07f449e41f880`. Local isolated checkout branch `fix/portable-r11-install`; the submitted live service and source are separate. Coverage remains the recorded 97.2242% within 3 mm and 99.9094% within 100 mm from the staged aggregate. This work makes no new scan or score.

## Checks

| Check | Result |
| --- | --- |
| New shallow public main clone | Passed, exact base commit |
| Organizer hangar | Passed, exact separately provided 1,707,884 byte file and SHA-256 |
| Updated GPU list | `pip check` passed and dry-run reported all packages satisfied in the independent verification environment created from the prior public install; missing ipctk/plyfile pins now included |
| Official CPU MuJoCo test; Warp, SciPy, igl and trimesh imports with CUDA hidden | Passed |
| Clean R11 core with synthetic die, two native survey configuration and dedicated explicit external output, old paths blocked | Passed, read-only preflight; no native acquisition |
| R11 desktop CLI check and web upload admission check | Both exit 0 using separate configured desktop interpreter; no service upload or GPU worker started |
| Original and S04 engineering fixture receipts | Exact audited SHA-256 values; unchanged station geometry and 15 IDs |
| Fresh output selection without any legacy workstation volumes | Passed isolated check with explicit `--external-only` root |
| Browser GPU worker invocation and subprocess environment | Correct configured interpreter, same `rebuild.r11_runner`, authorized root, output-local cache paths, existing launch authorization keys; subprocess construction only |

The original clean-install failure identified missing GPU dependencies, an absolute empty-hangar fixture receipt, S04 alternate receipt and original GPU interpreter. The new checkout packages the two previously verified fixture-only JSON receipts exactly, retains SHA-256 and seating checks, and resolves both from repository-local paths. The base receipt contains a historical preview path that the runtime does not open. Source/fixture identities and unchanged native capture implementation remain checked. Default interpreter resolution uses the current Python process with explicit environment overrides, rather than workstation-specific external Python/library paths.

The base source-manifest and submission archive are preserved at the exact original commit and on the original workstation. The portability branch's manifest describes only the updated source snapshot. New source hashes will intentionally differ from historical sealed capture hashes. The original archived run, source, audit and measurement receipts must remain tied to their original code. This update is for new fresh R11 launches from independently provisioned copies. It does not retrofit archived recordings or make R15 a fresh autonomous pipeline.

The tests did not exercise a real full-resolution acquisition, completed arbitrary-input PLY, physical installation, or changed deployment. Live judge worker and service remained in their existing directories, with CUDA hidden for local tests. No remote was updated by this verification. See [portable installer instructions](PORTABLE-INSTALL.md).
