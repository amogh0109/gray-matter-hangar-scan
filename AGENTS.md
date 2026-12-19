# Gray Matter project rules

Current project target, measured baseline and release direction are maintained in [GOAL.md](GOAL.md). Follow this goal together with the requirements below.

## Library simulator required from 2026-12-17

Enforce [all 17 rules](RULES.md) with [the FAQ](CHALLENGE.md). Amogh's additional requirement supersedes prior custom simulator requests. Use the official MuJoCo Python library for 3D simulation, rays, physics and contacts in rebuild/ and Pygame for desktop interaction. Three.js is display only. Keep old custom simulation, Embree workflows and recorded demos as historical artifacts only. Never use them as live data or fallback. Keep raised S01–S09 as the original baseline. Amogh subsequently authorized higher-density full-resolution trials including S01–S09 and S11–S17, with four perception slots reserved for the rover. Leave S10 retired. Use the recorded layout for each replay. The web and desktop runners must use the same acquisition and planning code. Report open requirements explicitly.

## Industrial hardware only, effective 2026-12-17

Amogh requires this across all Gray Matter work. It is stricter than the organizer's commercial hardware minimum in [CHALLENGE.md](CHALLENGE.md). Keep user requirements distinct from official rules.

- Before proposing **any physical component** as usable in a design, simulation, BOM or visualization, document current manufacturer evidence for its exact orderable model and variant, intended industrial use and an active purchase, distributor or quotation route. An explicit manufacturer RFQ route can qualify. Verify the configuration and included accessories. Keep unpriced items as RFQ or unknown until sourced. Do not double count bundled parts.
- Mark missing evidence, ambiguous variants, obsolete products and custom or unsuitable hardware as **GAP** or **excluded**. No invented hardware, generic substitute models, hobby or educational devices or unsupported product claims. Do not silently complete an assembly with unverified mounts, fasteners, cabling, power, safety equipment or other accessories.
- Treat all earlier concepts, visualizations, hardware assumptions and experiments as historical evidence only. Preserve them and recheck every part before reuse. Document eligibility separately from mechanical and electrical compatibility, integration, accuracy, safety, collision checks and simulation fidelity. Never infer validation from availability.
- Continuously record research, alternatives including rejections, decisions, modifications, results, uncertainty and corrections in dated project Markdown. Use [the industrial research index](research/industrial/README.md) for hardware. Link primary specifications and procurement pages with access dates, quantities, critical limits, USD price basis, model/CAD status and remaining blockers. Preserve history and append a dated summary with links to EXPERIMENTS.md as below.
- The orchestrator chat coordinates handoffs and reports results only. Assigned project chats own implementation and verification within their scopes. This solution chat owns implementation integration. Keep independent evaluation isolated. Never use object truth, offline scoring maps or true poses for planning, registration or cloud generation. Do not contact vendors, make purchases or publish without explicit authorization.

## Keep the experiment and research history

Append to [EXPERIMENTS.md](EXPERIMENTS.md) whenever you change the scanner setup, simulation, processing, evaluation or visualization, recalculate any statistics, or learn something from research or an experiment. Preserve past entries, unsuccessful experiments, regressions and corrections. Add corrections as new entries. This is project guidance and does not change the organizer's rules in CHALLENGE.md.

- Record the date, what changed and why, the comparison baseline, what stayed fixed, and links to relevant code, results or sources. State when a change was not measured.
- Lead with whole-object surface coverage within 3 mm. Compare the same sample set where possible and give changes in percentage points. Do not calculate individual bands or regional scores unless Amogh asks for them. Save other measured statistics with the run.
- Distinguish measured results from estimates, visibility checks and vendor claims. Explain what the evidence supports, limitations, and what it suggests testing next.
- The standard evaluation commands append run summaries and immutable-by-convention JSON snapshots. Check that a summary was saved and add the interpretation, research and any missing change details manually. For ad hoc commands, record the result directly. Do not count the act of updating this log as a new experiment.
