# Hangar Scan Challenge submission workspace

> Current reviewer update: [Final reviewer guide and verification status](RUN-AND-EVIDENCE.md) and [effective sensor evidence index](sensor-config.json). The earlier planning checklist below is retained for chronology. Open hardware evidence gaps are explicitly labeled **NOT VERIFIED**; other open requirements are described directly.


**Status as of 2026-12-18. Final implementation freeze; local submission candidate prepared with known gaps and delivery approvals outstanding.**

The organizer requires six deliverables within 48 hours of first sign-in. The frozen candidate uses the powered 15-head S04 arrangement (15 P40s, Robotnik RB-KAIROS+ with UR12e, four conservatively reserved base perception products, and one Zivid MR130). The R15 work is a rover-only continuation of that arrangement. The local final engineering candidate is frozen; no reviewer-accessible GitHub URL or reachable 120-hour simulation URL is recorded in this workspace.

## Start here

- [Final submission checklist](CHECKLIST.md) — deliverables, all 17 rules, acceptance evidence and form sequence.
- [Evidence and release packaging](REPRODUCTION.md) — exact current artifacts, restrictions on claims, release freeze and reproduction procedure.
- [Draft sensor evidence index](sensor-config-DRAFT.json) — machine-readable mapping of the 20 conservatively reserved products to existing source configurations, datasheets, parameters and gaps. It is an internal D3 preparation artifact rather than an active simulator configuration.
- [Submission candidate BOM and appended system write-up (PDF)](Gray-Matter-BOM.pdf) — itemized candidate cost basis and unresolved integration/price items. The editable [ledger](bom.csv) and [write-up](system-writeup.md) are packaging inputs.
- [Final run receipt](FINAL-RUN-RECEIPT.md) and [delivery status](DELIVERY-STATUS.md) — exact final metrics, source and result bindings, replay, file locations and external steps.
- [PDF build](build_bom.py) — locally generates the draft from the ledger and write-up; does not start a simulator.

The final independent staged R15 result is **97.2242% at 3 mm / 99.9094% at 100 mm**, unchanged from the preceding bounded R15 run. Five final exposures were rejected, adding zero rows. The staged union has separate rover launches and is distinct from the operator-interrupted R11 run (97.1299% / 99.9073%) and the separate 369-window frozen-wrist engineering result. No qualifying fresh autonomous 99.7% result is established.

The older `output/pdf/gray-matter-gst-bom-2026-12-17-v2.pdf` and `rebuild/portable/` documentation cover the previous unarmed D435f/Safety profile. They are valuable historical references, not the final package for the UR12e/MR130 candidate.

## Outstanding decisions

1. Existing frozen release has an independent final staged assessment; fresh arbitrary-object local and hosted execution remains an explicit unresolved requirement at freeze.
2. Exact Robotnik and Zivid pricing, remaining power/harness and structural estimates, source/configuration consistency and model/asset rights remain unresolved.
3. Amogh supplies or approves reviewer repository destination/access, hosted service destination/access and cost if any, and final form submission. Confirm the actual deadline shown by the organizer account and account email when authorized; no publication, message or submission has taken place here.

The source of organizer requirements is the [December 16 extraction](../CHALLENGE.md), [December 17 rules](../RULES.md), and supplied [sample PDF](../public/docs/sample-bom.pdf). Direct web retrieval of the brief, FAQ, form and sample on December 18 failed, so verify the live form before delivery. The local extraction links to the original pages.
