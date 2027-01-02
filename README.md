# TX-101 — Personal Autonomous Robot (RC2 Physics-True Checkpoint)

**The PC of robotics. Personal Autonomous Robot.**

The goal of this hardware programme is a **durable, inexpensive, universally useful** robot — a machine that entrepreneurs can assemble or buy at a reasonable price and put to work across many applications, positioned the way the PC enabled the internet revolution and the iPhone enabled the mobile revolution.

**TX-101 is the programme's first artifact**, not the whole claim: an open, physics-verified 6-DOF robot-arm station in the SO-101 kinematic class whose primary drivetrain uses three coaxial timing belts instead of disposable servo gearboxes.

---

## Explainer Video & Photorealistic CAD Preview

[![Watch zk0.bot · TX-101 Concept C-Rev2.10 Explainer v10 — 1080p X-Ray, True-Collision HF & 98-Part Explode (3:49)](https://img.youtube.com/vi/eGc9Pb3hIKc/maxresdefault.jpg)](https://youtu.be/eGc9Pb3hIKc)

Click the preview above to watch the **[3:49 zk0.bot TX-101 Concept C-Rev2.10 Explainer v10](https://youtu.be/eGc9Pb3hIKc)** — *"Autonomous Personal Robots — open-source for everyone to build the next robotics startup in their garage."* Rendered in **`1920×1080` `24 fps` Blender Cycles OptiX + live CAD-mesh MuJoCo `4.2.0` EGL** driven **100% by MuJoCo `4.2.0` contact physics** (zero welds, zero skipped frames, zero third-party watermarks, single locked Kokoro voice `0.13 dB` RMS spread, `0.45 s` cross-dissolves, UNANIMOUS blind 3-seat pre-upload audit **`3/3 PASS` (`0 P0, 0 P1`)**):
- **Photorealistic → Crystal X-Ray 4-Act Action (`85.5 s`, `mjEQ_WELD = 0`, `0` illegal contacts):** Sculpted `Ø268 mm` circular aluminum saucer dissolving to optical glass revealing twin USMCA `Pittman 14203 + PLG52 + red SWB-01 brakes`, striped rotating pulleys, animated `3MGT` belt markers, and the **`90×32 mm` 3-axis CNC open-front Delrin split-palm gripper** (central `14T` pinion, dual `49 mm` captured racks, `2×M2` Z-lap blades, `3.4 mm` ISO 13857 front slots) across `75 g` brass cube stack (`2.47 mm`), `J5` `90°` pin insert (`2.25 mm`), rated `500 g` steel lift (`133.0 mm`), and **peak horizontal singularity (`425.4 mm` w/ `500 g`, `J2 69% / J3 61%` steady hot cont., `H3 < 122 N` skull @ `0.15 m/s` SLS)**.
- **Live CAD-Mesh MuJoCo `4.2.0` True-Collision HF Benchmark (`55.3 s`, TRUE `Ø272/Ø268 mm` full-saucer collision + right-handed `+0.0191` hood, exact hot `65 °C` continuous torque caps, `0` welds, `0` saucer hits):** `43/45 (95.6%)` physically clear legacy scenes PASS at SO-101 bolt holes (`ring 25/25`, clear `tool 4/4`, clear `block 14/16`), plus `66/83` clear at `-80 mm` open-bench setback incl. `eye/spec00` (`+5.27 mm` clear of dome) & `15/15 (100%)` clear `tool` trays (cramped SO-101 props & `cable` sit inside the `Ø272 mm` keep-out zone and are tracked separately).
- **360° Exploded 98-Part Architecture & Honest Target BOM (`$1,050–$1,480` Qty 1 → `$680–$940` Qty 100, paper est.):** UNANIMOUS Round-10 blind 3-seat CAD/safety/sim sign-off **`3/3 PASS` (`0 P0, 0 P1`)** ([`docs/concept_c_rev2_panel_audit.md`](docs/concept_c_rev2_panel_audit.md)), plus Stage-2 `Concept C-Rev2.6` baseline **[Explainer v9 (`https://youtu.be/vmH_l_g9jOY`, 2:35)](https://youtu.be/vmH_l_g9jOY)** and Stage-1 `Rev 3.3f` reference **[Explainer v8 (`https://youtu.be/FaxWzGYV-Gw`, 4:41, All-5 SmolVLA HF `87/106`)](https://youtu.be/FaxWzGYV-Gw)**. *(`SIM_SCREENING_ONLY` · Physical bench gates `G2`–`G15` remain `OPEN` · **`GO_STAGE1_BENCH_ONLY`** on founder `HOLD` / `stage2_full_metal_ready = false`.)*

---

## Latest Design Key Facts (2027-01-01)

| Track / Gate | Current Status | Key Verified Metrics & Primary Records |
| :--- | :--- | :--- |
| **Repo & CI Baseline** | **`main @ ac85d38`** (`PR #5` merged) | One-command verifier [`software/verify_tx101_branch.py`](software/verify_tx101_branch.py) (`6/6 PASS`, `10/10` zero-CDN HTML tools, `229` pytest, `0` binary CAD blobs, `0` public-hygiene leaks). |
| **Stage-1 Hardware Freeze** | **`GO_STAGE1_BENCH_ONLY`** *(Founder **`HOLD`** 2026-12-31)* | 100% off-the-shelf single-axis bench cart ([`docs/stage1_bench_cart_verified.md`](docs/stage1_bench_cart_verified.md), `$526.81–$536.33` core / `~$616–$684` w/ front-stage & `G15` kits): blind 4-seat PO-4 audit **`4/4 PASS (0 P0)`** ([`docs/po4_pre_po_audit_final.md`](docs/po4_pre_po_audit_final.md)). Order remains **UNPLACED / on founder `HOLD`** (zero spend). |
| **US / Zero-REE Drives Study** | **Verified (`ADR-007`)** | [`docs/us_sourced_drives_trade_study.md`](docs/us_sourced_drives_trade_study.md): 19 US/allied suppliers checked against primary sources; zero-REE ferrite (`Anaheim` US-stocked `PARTIAL` COO; `AMETEK Pittman` PA/MX USMCA `VERIFIED` for strict China-free Stage-2); `Conifer` ferrite axial-flux Stage-3 watchlist. |
| **Stage-2 Aesthetics Direction** | **`Concept C-Rev2.10`** *(UNANIMOUS Round-10 `3/3 PASS`, `0 P0 / 0 P1`)* | Outward `402 mm` ears & `220 mm` square box rejected visually; Concept C v1 inline ferrite **falsified `0/3 FAIL`** ([`docs/concept_c_panel_audit.md`](docs/concept_c_panel_audit.md)); `Concept C-Rev2.6` signed off Round-6 **`3/3 PASS`**; Round-9 `C-Rev2.9` returned `2/3 PASS` (Seats 2 & 3 `PASS`, Seat 1 caught 1 split-plane P0 + 3 fastener/hub P1s). **Concept C-Rev2.10** closed ALL Round-9 P0/P1/P2 findings and passed **UNANIMOUS Round-10 blind 3-seat audit (`3/3 PASS`, `0 P0, 0 P1`)**: **`90.0 × 32.0 mm` 3-axis CNC open-front 2-piece Delrin/POM split palm** (split flush at `X = 83.55 / 83.75 mm`, `3.6 mm` roofs, `0.20–0.25 mm` axial rack guidance, `rear_ear` flush at `Z = +39.4 mm`, ZERO open side ports, ZERO protruding racks, built-in end stops at `0.60 / 69.60 mm`), **2-piece interlocking `9.5 × 4.0 mm` Z-lap `2×M2` bolted `rack_l/r + blade_l/r` jaws** (replaceable `4.0×14.0 mm` 6061 blades, `0.0 mm` added thickness), single central `Y=0` `m=0.8` `14T` pinion continuously engaging dual `49.0 mm` captured T-slot racks (`>=2.79` pitches both sides across `100%` of stroke, `Z=±4.40 mm` track floor clearing real rack tips), `3.4 mm` ISO 13857 Table 4 front slots (`14.5 mm >> 2.0 mm` to pinion), bolted `6061` `j6_gear_base` (`3.6 mm` rear wall, `16T→20T→14T`, `>=+1.6 mm` real-addendum clearance on every face), AGMA `m=0.6 16T/16T` bevel (`b/R_e=30.0%`, explicit `Ø7.6×3.4 mm` steel COTS hub clearing `1.50 mm` bulkhead by `+0.70 mm` / `3.57 mm` MD room & `j6_bevel_cap` by `>=+1.98 mm`), and **2-piece `6061-T6` `j6_motor_sleeve` (`1.70 mm` wall + symmetric `±X` M2 bolt ears + direct thermal bridge to `j6_gear_base`) + M2-bolted `j6_motor_endcap`** (`1.2 W` foldback → `41.8 °C < 51 °C`, `G10_soak_test_required`). Verified live: **`98/98` single-manifold solids**, **`38,944/38,944 = 0.0000 mm³`** (incl. `0.6/36.0/69.6 mm` stroke mesh assertions + 9 split `wrist_pitch`/`wrist_roll` ROM sweeps covering `q4 = ±100°, q5 = 90/180°` open jaws; `10.1571 kg`; `425.5 mm` reach; exact per-body OCCT inertia + 3-box composite MuJoCo `4.2.0`: `83.3%` J1 / `69.6%` J2 / `58.0%` J3 / `78.1%` J4 / `34.7%` J5 hot, `SWB-01` `3.36×/4.24×`, `3MGT` `1.92×/2.43×`, `H3` `< 122 N` skull, `10.7 N / 2.06 N/cm²` J6 pinch, `3/3` zero-weld tasks w/ `0.55 mm` cube, `2.18 mm` pin, `95.55 mm` `500 g` lift, `0` illegal contacts). *(Explainer `v10` above showcases `Concept C-Rev2.10` live; G6 drawings & G2–G15 bench OPEN.)* |
| **Stage-2 Extended-Reach Option** | **`Concept C-Rev2.11`** *(UNANIMOUS Round-11 R2 `3/3 PASS`, `0 P0`)* | **Single-hub index: [`docs/concept_c_rev211_release_index.md`](docs/concept_c_rev211_release_index.md)** · [`docs/concept_c_rev2_stretch_trade_study.md`](docs/concept_c_rev2_stretch_trade_study.md), [`docs/concept_c_rev211_manufacturing_schedule.md`](docs/concept_c_rev211_manufacturing_schedule.md) (`99/99` parts: `87` unchanged, `11` modified, `1` new; `34/34` CNC BTF audit) + [`docs/concept_c_rev211_rfq_pack.md`](docs/concept_c_rev211_rfq_pack.md) (`55`-part first-article `H7`/`js6` & `12`-CMM RFQ pack, zero quotes) + [`docs/concept_c_rev211_tolerance_stackup.md`](docs/concept_c_rev211_tolerance_stackup.md) (`16`-chain WC+RSS fit & belt stack-up: `13` PASS + `3` quantified `G6_CAD_ACTION_REQUIRED` pre-machining fixes, live-OCCT verified `0.0000 mm³` incl. flush-bolted `MR74ZZ` POM pockets, `11/11` internal forearm checks & `231`-angle `1°` ROM sweep in [`docs/concept_c_rev211_pre_g6_cad_verification.md`](docs/concept_c_rev211_pre_g6_cad_verification.md)), [`docs/concept_c_rev211_hardware_kit.md`](docs/concept_c_rev211_hardware_kit.md) (`46/46` COTS + `3/3` ISO 13050 belts + `19` `G6` bins), [`docs/concept_c_rev26_g6_detail_pack.md`](docs/concept_c_rev26_g6_detail_pack.md), [`docs/concept_c_rev211_commissioning_contract.md`](docs/concept_c_rev211_commissioning_contract.md) (`10/10` firmware invariants) + [`docs/concept_c_rev211_bench_test_cards.md`](docs/concept_c_rev211_bench_test_cards.md) (strict `G2–G15` bench grader & test cards), [`docs/concept_c_rev211_assembly_runbook.md`](docs/concept_c_rev211_assembly_runbook.md) (`99/99` bench build sequence), [`docs/concept_c_rev211_harness_and_umbilical_spec.md`](docs/concept_c_rev211_harness_and_umbilical_spec.md) (`Ø36/Ø20 mm` umbilical fill & RS-485 audit), [`docs/concept_c_rev211_maintenance_and_spares.md`](docs/concept_c_rev211_maintenance_and_spares.md) (field serviceability & `19`-bin spares), & offline [`tools/rev211-bom-explorer/index.html`](tools/rev211-bom-explorer/index.html) / [`tools/rev211-coax-inspector/index.html`](tools/rev211-coax-inspector/index.html) / [`tools/rev211-bench-dashboard/index.html`](tools/rev211-bench-dashboard/index.html) / [`tools/rev211-g6-harness-inspector/index.html`](tools/rev211-g6-harness-inspector/index.html) (`--variant c_rev211` in `tx101_concept_c_rev2_dome_study.py` where default stays `c_rev210`, plus one-command [`cad/export_concept_c_rev2_release_pack.py`](cad/export_concept_c_rev2_release_pack.py) URDF/MJCF/STL/STEP & [`cad/tx101_concept_c_rev211_laser_dxfs.py`](cad/tx101_concept_c_rev211_laser_dxfs.py) `9/9` flat-plate + `4/4` nested laser DXF exporters; incremental BOM `+$7.80–$18.00` Qty 1 / `+$2.85–$6.00` Qty 100 paper est.): Pareto `L1 = 161.3 / L2 = 182.0 mm` (`R = 473.8 mm`) over identical `Ø272/Ø268 mm` saucer, twin `Pittman 14203 + PLG52 + SWB-01` drives, and `90×32 mm` split-palm gripper (`73/73` unchanged subassembly STLs SHA-256 bit-identical); primary stock Gates GT3 **`426-3MGT-15`** (`+0.834 mm` take-up) + Gates-compliant `Ø18.0 mm` backside roller (frozen Round-11 R2 `+1.6 mm` stadium blister superseded pre-G6 by `S3` exact `b_bot = -pi/2 - phi_bot` → `5.80 mm` slot `z_i = 18.60..24.40 mm` & `z_stad = 18.60..24.80 mm`) + proximal 6061 `f_cross_tie` (`5.15×` Vierendeel forearm stiffness) + `j4_motor`-aligned vents; **`99/99` single-manifold solids (`10.2440 kg`, `39,825/39,825 = 0.0000 mm³`)**, coupled `J2 82.3%` / `J3 66.1%` / `J4 78.1%`, `SWB-01 2.84×/3.72×`, `3MGT 1.63×/2.13×`, **`+30 N` better non-singular `H3` (`248.85 N` vs `278.80 N`)**, `J1` `1.10 s` motor cap (`83.9%`) / `>= 2.80 s` cubic SLS (`13.0%`), **`8/8` Wegiel-30 zero-weld PASS** incl. `a8` `r = 413.55 mm` roundtrip (`4.04 / 5.10 mm`, `R_zz = 1.0000`, `0` hits), **`8/8` Challenging Tasks zero-weld PASS** (horizontal egg `2.23 N/jaw`, `473.6 mm` `500 g` singularity `82.3%` `J2`, `45°` `23.8 mm` chess w/ stock `14 mm` blades `0.00 mm` shift, `0` hits), and **TRUE-`Ø272 mm` HF `100.0%` clear in BOTH modes: `45/45 (100.0%)` Mode A (`dx=0`) & `66/66 (100.0%, +31 scenes)` Mode B (`dx=-80 mm`: `block 18/18, eye 8/8, ring 25/25, tool 15/15`, `0` welds, `0` mid-rollout saucer hits across all `111/111` clear episodes)**. |
| **All-5 SmolVLA HF Zero-Weld** | **`87/106` (`82.1%`)** Rev 3.3f · **`43/45` (`95.6%`)** True-Ø272mm C-Rev2.10 | [`docs/hf_corpus_20261201_tx101_report.md`](docs/hf_corpus_20261201_tx101_report.md): Rev 3.3f **`83/83` (`100.0%`)** rigid/articulated (`block 20/20`, `eye 18/18`, `ring 25/25`, `tool 20/20`) + `4/23` `cable` stock `G11-FTO`. Stage-2 `Concept C-Rev2.10` ([`docs/concept_c_rev26_hf_dropin_screening.md`](docs/concept_c_rev26_hf_dropin_screening.md), exact hot `65 °C` continuous torque caps `±2.57/4.62/4.47/1.13/0.45/0.60 N·m`, `mjEQ_WELD = 0`, zero task-object edits): `r_core = 56 mm` kinematic open-bench ablation hits **`83/83 (100.0%)`** (`20/20`, `18/18`, `25/25`, `20/20`); **TRUE `Ø272/Ø268 mm` full-saucer collision + right-handed `+0.0191` hood** verifies **`43/45 (95.6%)`** on all physically clear scenes at SO-101 bolt holes (`dx = 0 mm`: `ring 25/25`, clear `tool 4/4`, clear `block 14/16`) and clears **`66/83`** scenes at `-80 mm` open-bench setback (`35/66` PASS incl. **`eye/spec00` `+5.27 mm` clear of dome** & **`15/15 (100%)`** clear `tool` trays; cramped SO-101 props & `cable` sit inside the `Ø272 mm` keep-out zone). *(Explainer `v10` LIVE at `https://youtu.be/eGc9Pb3hIKc`, `3:49` `1080p`, UNANIMOUS blind `3/3 PASS`.)* |
| **Chess (`Wegiel30`) & Challenging** | **`8/8` + `22/22` + `8/8` PASS** | `Wegiel Royal 30` (`30.10 mm/sq`, `mjEQ_WELD=0`): `22/22` Gate 3b pocket-offset (`0.00 mm` neighbor shift vs SO-101 `0/15`), `8/8` full 6-piece set (`4.03 s` mean cycle); [`docs/challenging_tasks_benchmark.md`](docs/challenging_tasks_benchmark.md) **`8/8 PASS`** zero-weld. |
| **Physical Bench Gates** | **`G2–G15 OPEN`** | `SIM_SCREENING_ONLY` · `stage2_full_metal_ready = false` · Zero purchases & zero supplier outreach executed. |

---

## Who TX-101 Is For

- **Entrepreneurs, labs, and builders** who need a repairable, field-durable robot-arm station in the SO-101 kinematic class without proprietary gearbox lock-in.
- **Robotics engineers and independent verifiers** who want to audit every mechanical, electrical, tactile, and safety claim directly from primary MuJoCo 4.2.0 model files and simulation outputs.
- **Policy and embodied-AI developers** training or evaluating manipulation policies (LeRobot / SO-101 ecosystem) on reproducible hardware with honest, documented bench gates.

---

## Checkpoint Status: RC2 "Physics-True" (`rc2-physics-true-2026-12-20`)

RC2 is a **design release candidate**, **not a build release**. Every physics-verifiable requirement in the RC2 campaign has been independently re-run and certified (`CERTIFIED-WITH-CORRECTIONS` for simulation; `CERTIFIED` for visual/x-ray renders):

- **Whole-task pick-and-place (`H1`):** PASS across all 5 primary criteria and 4 strict variants in both design friction (`μ = 1.2`) and dusty friction (`μ = 0.5`) worlds for all three motor branches.
- **ISO/TS 15066 crash screening (`H3`, rigid-deck 280 N blunt transient ceiling):** Branch A (`50.4:1`) **PASSES** (`244.33 N` coast / `258.63 N` driven with rate taper; `287.60 N` legacy no-taper figure carried conservatively for bumper sizing `A_eff ≥ 1.20 cm²`). Branch B (`86.4:1`) fails driven (`317.37 N`); Branch C (`176.4:1`) fails both (`389.05 N` coast / `352.11 N` driven).
- **Physical bench gates remain open (`G2`–`G15`):** Simulation results are never presented as bench results. Cutting metal remains gated on physical bench closure, starting with **G3** (motor bench freeze).

### Rev 3.3f Screening Candidate (`main @ ac85d38`, `PR #5` Merged · `GO_STAGE1_BENCH_ONLY`)

- **Single Source of Truth (`< 0.5 mm` CI parity):** [`cad/tx101_rev33f_ssot.json`](cad/tx101_rev33f_ssot.json) (`L1=140.0`, `L2=155.0`, `L_wrist=63.7`, `Z_pad=-60.0 mm`, `354-3M-6` belt, `10.7 N/jaw` pinch, `μ=1.2`, `condim=3`), checked by `pytest -q software/` (`software/test_tx101_ssot_parity.py`) and `python software/verify_tx101_branch.py`.
- **Certified SO-101 Drop-In Report:** [`docs/so101_dropin_sim_report.md`](docs/so101_dropin_sim_report.md) — [`simulation/tx101_rev33_dropin.xml`](simulation/tx101_rev33_dropin.xml) scores **`22 / 35` (`62.9%`)** zero-weld vanilla (`eye_drops_to_basket 15/15`), **`26 / 35` (`74.3%`)** with pure-stdlib drop-in helpers (`block_stack 10/13`, `tool_insert 1/7`; weld-assisted `cable_clip 20/20` separated strictly).
- **Full HF `corpus-20261201/` 108-Package Zero-Weld Sweep:** [`docs/hf_corpus_20261201_tx101_report.md`](docs/hf_corpus_20261201_tx101_report.md) — **`87 / 106` (`82.1%`)** zero-weld across all 5 SmolVLA tasks (**`83 / 83` = `100.0%`** rigid/articulated: `block 20/20`, `eye 18/18`, `ring 25/25`, `tool 20/20`; **`cable 4/23` = `17.4%`** stock `G11-FTO` pads; vs `1/96` blind legacy replay; `+2` HF missing-scene gaps).
- **Rev 3.3f Simplification, Audit & Bench Cards (`G13`/`G15`):** [`docs/rev3_simplification_and_audit.md`](docs/rev3_simplification_and_audit.md) — blind 4-expert audit closure, `221` CAD solids (`56` modeled fasteners; expanded from initial `205`-solid reach-balance pass), and executable physical pass/fail cards for `G13` & `G15`.
- **Pre-PO Readiness & Stage-1 Bench Cart (`GO_STAGE1_BENCH_ONLY`):** [`docs/po_readiness_tracker.json`](docs/po_readiness_tracker.json) (**`PO-1`–`PO-4` ALL DONE** for Stage-1; `stage2_full_metal_ready = false`) · [`docs/po4_pre_po_audit_final.md`](docs/po4_pre_po_audit_final.md) (blind 4-expert PO-4 Round-2 **`4/4 PASS, 0 P0`**) · [`docs/stage1_bench_cart_verified.md`](docs/stage1_bench_cart_verified.md) (100% off-the-shelf US-stocked bench cart).
- **US-Sourced Drives Trade Study & Concept C v1 Blind Audit (`ADR-007`):** [`docs/us_sourced_drives_trade_study.md`](docs/us_sourced_drives_trade_study.md) + [`docs/concept_c_panel_audit.md`](docs/concept_c_panel_audit.md) (blind 3-seat panel `0/3 FAIL` falsifying inline-link ferrite motors → Stage-2 `Concept C-Rev2` sculpted circular-dome coaxial-belt hybrid).
- **8-Task Challenging Physics-True Suite (`SIM_SCREENING_ONLY`):** [`docs/challenging_tasks_benchmark.md`](docs/challenging_tasks_benchmark.md) — [`simulation/tx101_challenging_tasks.py`](simulation/tx101_challenging_tasks.py) scores **`8 / 8 PASS` zero-weld** in MuJoCo `4.2.0` (`[0.60, 84.60] mm` pad gap, `10.715 N/jaw`, independent bump observer: flexible wire routing, fragile raw egg at `2.23 N/jaw`, `J5` `90°` hex-driver insert, `500 g` `479.2 mm` singularity at `FoS = 4.60×`, `8.96 N·m` observed bump back-drive recovery, 3-block tower `0.9 mm`, `Ep 18`-inspired `104.7 mm` broom-sweep rescue, and `7.5"` crowded-rank chess move `err = 0.8 mm` / `nb_shift = 1.09 mm`).

---

## Repository Map (Clean Final-Design Tree)

| Path | Contents |
|---|---|
| [`DESIGN.md`](DESIGN.md) | Complete RC2 specification + Sprint 20 amendments (`Tr8×8` opposed parallel `J6` first-article default, three-belt coaxial drivetrain, locked jackscrew idler, `DRV8873H` / `DRV8243H-Q1` + protected 24 V bus, `G11-FTO` strain-gauge default + lab-only `LPS28DFW`, Branch A default + B/C alternatives, BOM, Gates `G1`–`G15`). |
| [`BOM.md`](BOM.md) | Standalone purchasable line-item Bill of Materials separating `BENCH-FIRST` / `BUY` lines from `NOT YET FROZEN` gated items (`G2`–`G15`), enforcing Branch A default vs Branch B/C `ALTERNATE - DO NOT BUY` and explicit `DO-NOT-BUY` bans. |
| [`DECISIONS.md`](DECISIONS.md) | Dated ADR index, quantitative root-cause records for every load-bearing RC2 decision, one-line Eliminated Alternatives, and 3–5 line Quantitative Rejection Cards with Re-open Triggers. |
| [`analysis/`](analysis/supply-chain.md) | Deep-dive engineering analyses grounded strictly in the RC2 record: [`supply-chain.md`](analysis/supply-chain.md), [`materials.md`](analysis/materials.md), [`simplicity.md`](analysis/simplicity.md), [`maintainability.md`](analysis/maintainability.md), [`durability.md`](analysis/durability.md). |
| [`simulation/`](simulation/OBJECTIVE.md) | Complete independent MuJoCo 4.2.0 verification package: all 12 RC2 XML models, task/crash/tactile/calibration/FOV runners, certified `branch_results.json` and trajectories, [`PHYSICS_TRUE_REPORT.md`](simulation/PHYSICS_TRUE_REPORT.md), [`SIM_VERIFICATION.md`](simulation/SIM_VERIFICATION.md), and [`RENDER_REVERIFICATION.md`](simulation/RENDER_REVERIFICATION.md). |
| [`viewer/`](viewer/index.html) | Self-contained static WebAssembly live MuJoCo 4.2.0 viewer (`index.html` + `assets/` including certified still posters and x-ray video; zero server or external runtime calls). |
| [`CHECKPOINT.md`](CHECKPOINT.md) | Freshly generated SHA-256 manifest of every file shipped in this repository, plus cross-check hashes for the Hugging Face media dataset. |
| [`PROVENANCE.md`](PROVENANCE.md) | Full licence audit, explicit exclusion list, cryptographic SHA-256 commitment to the sealed internal design archive, and disclosure policy. |
| [`LICENSE`](LICENSE) | Apache License 2.0. |

---

## First-Principles Independent Verification Path

Any independent reviewer can verify the RC2 physics record from scratch:

```sh
pip install "mujoco==4.2.0" numpy
# 1. Inspect the pre-run objective and pass/fail tolerances
cat simulation/OBJECTIVE.md

# 2. Re-run whole-task verification from the shipped RC2 XMLs
python simulation/run_rc2_task.py

# 3. Re-run ISO/TS 15066 crash screening (T5) and tracking (T3)
python simulation/spot_t3t5.py

# 4. Re-run the LPS28DFW Mode-2 tactile battery (792 trials, 15 cells)
python simulation/tactile_battery_rc2.py

# 5. Verify repository integrity against the checkpoint manifest
sha256sum -c CHECKPOINT.md
```

Compare your outputs directly against `simulation/branch_results.json`, `simulation/spot_t3t5_results.json`, `simulation/tactile_rc2_results.json`, [`simulation/PHYSICS_TRUE_REPORT.md`](simulation/PHYSICS_TRUE_REPORT.md), [`simulation/SIM_VERIFICATION.md`](simulation/SIM_VERIFICATION.md), and [`simulation/RENDER_REVERIFICATION.md`](simulation/RENDER_REVERIFICATION.md). Engine version matters: all certified outputs are **MuJoCo 4.2.0**.

To inspect the live interactive 3D viewer locally, serve `viewer/` with any static HTTP server (for example `python3 -m http.server -d viewer 8080`). Certified still poster path for website integration: [`viewer/assets/tx101-rc2-iso-e6p7xb0w.png`](viewer/assets/tx101-rc2-iso-e6p7xb0w.png) (and stable alias [`viewer/poster-iso.png`](viewer/poster-iso.png), matching Hugging Face `stills/rc2/still_iso_labelled.png`).

---

## Licences & Cross-References

- **This repository (design docs, models, simulation scripts, static viewer bundle):** **Apache-2.0** ([`LICENSE`](LICENSE)).
- **Companion Media Dataset (`sim-only`; renders, x-ray videos, camera-FOV stills, procedural textures, 39 files):** **CC BY 4.0** — **[`zk0bot/tx-101-media`](https://huggingface.co/datasets/zk0bot/tx-101-media)**.
- **Public Programme Site & Interactive Viewer:** **[`zk0.bot`](https://zk0.bot)** — hosted viewer at **[`zk0.bot/assets/tx101-viewer/`](https://zk0.bot/assets/tx101-viewer/)** (served by [`zk0bot/zk0-web`](https://github.com/zk0bot/zk0-web)).
- **zk0 Org Repo Map (GitHub + Hugging Face):** **[`zk0bot/zk0/docs/REPO_MAP.md`](https://github.com/zk0bot/zk0/blob/main/docs/REPO_MAP.md)** — cross-org navigation map (live; merged via `zk0bot/zk0#185`).
- **Shared 3T OODA Asset Index (`zk0-asset-index-v1`):** **[`zk0bot/3t-ooda-assets`](https://huggingface.co/datasets/zk0bot/3t-ooda-assets)** (active, `sim-only` / `internal-bench`, `v5 PBR @ 500858be`) — hosts `tx101_rc2@1.0.0`, chess sim-only parity report, and `SO-101` companion bundles (TX-101 hardware/design remains deliberately decoupled in this repo; physical TX-101 parity owed). Historical archive: **[`zk0bot/so101-popos-community-v3`](https://huggingface.co/datasets/zk0bot/so101-popos-community-v3)**. Org hub & collections: **[`huggingface.co/zk0bot`](https://huggingface.co/zk0bot)**.
- **AI / Policy Programme (deliberately separate repository):** **[`zk0bot/zk0`](https://github.com/zk0bot/zk0)** — hardware and AI model programmes remain decoupled by design: separate artefacts, separate review cadence, separate releases.

---

## Disclosure Policy

This repository ships only the clean, final, physics-verified RC2 design tree so engineers and builders can read, audit, and reproduce the design without wading through superseded revisions or raw drafting transcripts. Internal deliberations, superseded revisions, and raw review seat papers are kept out of this tree and preserved in a sealed archive committed by SHA-256 in [`PROVENANCE.md`](PROVENANCE.md). Upon concrete external verification challenge to any decision or derivation in this repository, the relevant scrubbed deliberation records may be published in a separate archive repository — never merged into `zk0bot/tx-101`.
