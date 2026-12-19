# Current delivery update — 18 December 2026

> Current reviewer update: [Final reviewer guide and verification status](RUN-AND-EVIDENCE.md) and [effective sensor evidence index](sensor-config.json). The earlier planning checklist below is retained for chronology. Open hardware evidence gaps are explicitly labeled **NOT VERIFIED**; other open requirements are described directly.


The public GitHub repository contains the frozen simulator code and the revised three-page BOM documentation. The priced and benchmark estimate subtotal is $621,987 USD; exact integrated rover and MR130 camera quotes and essential installation costs are still open. See [price evidence and remaining technical gaps](PRICE-AND-RELEASE-NOTE.md) and the [revised BOM](Gray-Matter-BOM.pdf).

The [public best scan](https://amogh0109.github.io/gray-matter-hangar-scan/best/) contains the sealed staged R15 aggregate, independent report, progressive measured preview and full PLY download. The judge-facing upload URL and its access fragment are provided separately on the submission form. The fresh uploaded job is running, without a final PLY yet. The hosted and local completion requirements and 120-hour post-submission availability remain unverified.

The original frozen delivery snapshot below records pre-publication status. It is retained for history.
# Local submission delivery status

The implementation freeze is in effect. No external form has been submitted and no remote repository or hosted simulation has been created by this chat.

## Prepared files

| Deliverable | Local file / location | State |
| --- | --- | --- |
| D1 + D2 + D6 | [Gray-Matter-BOM.pdf](Gray-Matter-BOM.pdf), five pages; table with itemized sourced estimate and premium Notes, write-up appended; editable `bom.csv` and `system-writeup.md`. | Ready as a disclosed-gap candidate. Installed total is unknown and exact RFQs/cabling/other integration items remain outstanding. $530,540 USD quantified subtotal. |
| D3 | [sensor-config-DRAFT.json](sensor-config-DRAFT.json) plus exact underlying sensor/runtime profiles in source package. | Partial. Twenty conservatively reserved perception products; exact delivered base variants/duties, calibration and other applicable numeric parameters unresolved. |
| D4 | `E:\GrayMatter-submission\20261218-final\repository` and `gray-matter-source.zip`; `archive-receipt.json` records the exact digest. | Local final source snapshot and result documentation. No remote repository; no clean-independent fresh execution proven. |
| D5 | R11 existing local upload service and R15 existing read-only local replay; [technical reproduction notes](REPRODUCTION.md). | Open. A judge-accessible link supporting fresh arbitrary autonomous STL → PLY and uptime for 120 h is not established for R15. |
| Required point cloud | Existing R11 virtual binary `merged.ply` from sealed native evidence; staged R15 fixed/accepted wrist native streams archived on E: and referenced in continuation manifests. | R11 sealed SHA-256 and exact byte count, interrupted. R15 replay serves new wrist PLY; current staged aggregate score is not evidence of a separately downloadable all-stage merged PLY. |
| Required logs / models / replay | `local-evidence` in external package and original E: job trees; source/model assets in repository. | Preserved actual receipts; final run sealed with zero recorded events, zero accepted exposures and guarded relocalization stop. Zero recorded events in engineering trials cannot establish exhaustive collision certification. |

## Source and result seal

Final snapshot: `E:\GrayMatter-submission\20261218-final\gray-matter-source.zip`; see its `archive-receipt.json`, `source-binding-receipt.json`, and separate `local-evidence` folder for final bindings. Initial freeze archive: `E:\GrayMatter-submission\20261218-frozen-review\gray-matter-source.zip` (23,419,326 bytes, SHA-256 `08c2a049c8b277a639a484a3cf2f7013d274e2a883d68c8c98f74ef689733554`). ZIP CRC, exact member inventory and individual SHA-256 checks passed. All 30 source-module bindings in `E:\GrayMatter-runs\r15-final-20261218-1758\r15-request.json` were matched to the initial archive manifest. Copies of compact receipts for R11–R15 including the final stage are local, outside the source ZIP. Native measurements, large motion logs, fixed blocks, clouds and reference samples remain at their original E: paths. Source files and licenses are packaged for review; Zivid/OA111 CAD distribution terms and other asset rights must be confirmed before publication. Organizer STLs are excluded and their fingerprints captured.

## Form acceptance and manual steps

The saved organizer submission form requires GitHub repository URL, simulation URL, BOM PDF (upload <=10 MB or link in repository), full name and email. Optional video (MP4/MOV/WebM <=20 MB or cloud link), resume (PDF <=5 MB), and profile links. The official form must be reviewed live at [GrayMatter Robotics submission](https://gmr-hack-26.vercel.app/submit); direct retrieval earlier failed and requirements were transcribed from saved organizer material. Do not substitute local `127.0.0.1` URLs as reviewer links. Record the actual 48-hour deadline and verify the linked service availability window is 120 hours after submission.

## Existing local replay and portable PLY output

These commands are for the original developer workstation and use existing sealed acquisition files. They do not start a new acquisition. The R11 viewer is the existing route to a complete stitched PLY for the interrupted R11 run. The 20,451,313,308-byte virtual PLY has SHA-256 `574fd4bc910303f086018cd3d2565da107e0b54bd705e3c487b60210e059f1f1`. Download only when needed to avoid a 20.45 GB duplicate, and target the E: drive. The R15 continuation preview exposes the current stage's native registered wrist PLY and displays the separate cumulative offline score.

```powershell
# From the original project directory; use an unused local port if needed.
.venv-rebuild\Scripts\python.exe -B -m rebuild.r11_stopped_web 'E:\GrayMatter-runs\r11-da6d226372705d7a381b' --port 5207
# On another terminal, only if a materialized R11 output is needed:
curl.exe --fail --output 'E:\GrayMatter-submission\r11-interrupted-merged.ply' 'http://127.0.0.1:5207/merged.ply'
Get-FileHash -Algorithm SHA256 -LiteralPath 'E:\GrayMatter-submission\r11-interrupted-merged.ply'

# Existing bounded R15 recording, not a fresh judge upload:
.venv-rebuild\Scripts\python.exe -B -m rebuild.r15_replay 'E:\GrayMatter-runs\r15-rover-short-20261218' --port 5212
```

Existing localhost replay links: [R11 interrupted merged recording](http://127.0.0.1:5207/), [R15 bounded wrist replay](http://127.0.0.1:5212/). Actual source and data receipts preserve original drive paths. The [final run receipt](FINAL-RUN-RECEIPT.md) includes verified terminal assessment, SHA-256 bindings and a final-stage replay command. A separate complete staged aggregate PLY seal remains missing.

- Final result references and labels, the BOM write-up, and final source/documentation seals have been updated to reflect the terminal assessment. The final source archive is byte-verified; see its accompanying archive receipt for exact SHA-256.
- After explicit delivery approval, confirm destination GitHub repository and reviewer access, make source reachable, and verify a clean clone. The source package must not be represented as an independently verified portable install. If reviewers cannot run the existing build, disclose that limitation.
- After explicit deployment approval, confirm destination and authorized hosting/access; the service has to accept judge uploads and deliver fresh stitched PLY plus reports/logs and visual replay, not just display an existing sample result. An authorized host and a working 120-hour URL are currently missing. The R15 continuation cannot satisfy this fresh-upload requirement without additional integration work, which has been frozen.
- Review the final BOM and form inputs. Select **Check submission**, review, then select **Send submission** only after specific final delivery approval. Preserve organizer submission ID/confirmation and maintain the service for the required window.

All 17 rule dispositions and six deliverables are documented in [CHECKLIST.md](CHECKLIST.md), with the run data interfaces in [REPRODUCTION.md](REPRODUCTION.md). Do not mark a requirement completed solely because a file describing it is present. The approved freeze means no further simulation fixes will be attempted by this chat.
