# TX-101 — Personal Autonomous Robot (RC2 Physics-True Checkpoint)

**The PC of robotics. Personal Autonomous Robot.**

The goal of this hardware programme is a **durable, inexpensive, universally useful** robot — a machine that entrepreneurs can assemble or buy at a reasonable price and put to work across many applications, positioned the way the PC enabled the internet revolution and the iPhone enabled the mobile revolution.

**TX-101 is the programme's first artifact**, not the whole claim: an open, physics-verified 6-DOF robot-arm station in the SO-101 kinematic class whose primary drivetrain uses three coaxial timing belts instead of disposable servo gearboxes.

---

## Explainer Video & Photorealistic CAD Preview

[![Watch zk0.bot · TX-101 Concept C-Rev2.6 Explainer v9 — 1080p Translucent X-Ray & Singularity (2:35)](https://img.youtube.com/vi/vmH_l_g9jOY/maxresdefault.jpg)](https://youtu.be/vmH_l_g9jOY)

Click the preview above to watch the **[2:35 zk0.bot TX-101 Concept C-Rev2.6 Explainer v9](https://youtu.be/vmH_l_g9jOY)** — *"Autonomous Personal Robots — open-source for everyone to build the next robotics startup in their garage."* Rendered in **`1920×1080` `24 fps` Blender Cycles OptiX** driven **100% by MuJoCo `4.2.0` recorded `xpos`/`xquat` contact physics** (zero welds, zero skipped frames, zero Telestax logos, single locked Kokoro voice, `0.45 s` cross-dissolves, blind 3-seat video audit **`3/3 PASS` (`0 P0, 0 P1`)**):
- **4-Act Photorealistic → Translucent X-Ray Action (`70.6 s`, `mjEQ_WELD = 0`, `0` illegal contacts):** Sculpted `Ø268 mm` circular aluminum saucer exterior dissolving cleanly to optical glass revealing twin USMCA `Pittman 14203 + PLG52 + red SWB-01 brakes`, striped rotating pulleys, and forward-synchronized `3MGT` belt markers across `75 g` cube stack (`3.57 mm`), `J5` `90°` pin socket insert (`2.21 mm`), rated `500 g` steel lift (`134.5 mm`), and **full horizontal singularity (`424.6 mm` live / `424.7 mm` reach w/ `500 g`, `J2 ≤ 70% / J3 ≤ 67%` hot, `H3 < 122 N` skull @ `0.15 m/s` SLS)**.
- **360° Exploded 93-Part Architecture & Honest Target BOM (`$1,050–$1,480` Qty 1 → `$680–$940` Qty 100, paper est.):** Round-6 blind 3-seat CAD/physics sign-off **`3/3 PASS` (`0 P0, 0 P1`)** ([`docs/concept_c_rev2_panel_audit.md`](docs/concept_c_rev2_panel_audit.md)), machinist G6 detail pack ([`docs/concept_c_rev26_g6_detail_pack.md`](docs/concept_c_rev26_g6_detail_pack.md)), and Stage-1 `Rev 3.3f` reference **[Explainer v8 (`https://youtu.be/FaxWzGYV-Gw`, 4:41, All-5 SmolVLA HF `87/106`)](https://youtu.be/FaxWzGYV-Gw)**. *(`SIM_SCREENING_ONLY` · Physical bench gates `G2`–`G15` remain `OPEN` · **`GO_STAGE1_BENCH_ONLY`** on founder `HOLD` / `stage2_full_metal_ready = false`.)*

---

## Latest Design Key Facts (2026-12-31)

| Track / Gate | Current Status | Key Verified Metrics & Primary Records |
| :--- | :--- | :--- |
| **Repo & CI Baseline** | **`main @ ac85d38`** (`PR #5` merged) | One-command verifier [`software/verify_tx101_branch.py`](software/verify_tx101_branch.py) (`7/7 PASS`, `208` pytest, `0` binary CAD blobs, `0` public-hygiene leaks). |
| **Stage-1 Hardware Freeze** | **`GO_STAGE1_BENCH_ONLY`** *(Founder **`HOLD`** 2026-12-31)* | 100% off-the-shelf single-axis bench cart ([`docs/stage1_bench_cart_verified.md`](docs/stage1_bench_cart_verified.md), `$526.81–$536.33` core / `~$616–$684` w/ front-stage & `G15` kits): blind 4-seat PO-4 audit **`4/4 PASS (0 P0)`** ([`docs/po4_pre_po_audit_final.md`](docs/po4_pre_po_audit_final.md)). Order remains **UNPLACED / on founder `HOLD`** (zero spend). |
| **US / Zero-REE Drives Study** | **Verified (`ADR-007`)** | [`docs/us_sourced_drives_trade_study.md`](docs/us_sourced_drives_trade_study.md): 19 US/allied suppliers checked against primary sources; zero-REE ferrite (`Anaheim` US-stocked `PARTIAL` COO; `AMETEK Pittman` PA/MX USMCA `VERIFIED` for strict China-free Stage-2); `Conifer` ferrite axial-flux Stage-3 watchlist. |
| **Stage-2 Aesthetics Direction** | **`Concept C-Rev2.6`** *(Round-6 **`3/3 PASS`**, `0 P0, 0 P1`)* | Outward `402 mm` ears & `220 mm` square box rejected visually; Concept C v1 inline ferrite **falsified `0/3 FAIL`** ([`docs/concept_c_panel_audit.md`](docs/concept_c_panel_audit.md)). **Concept C-Rev2.6** (`93/93` single-manifold solids, `20,423/20,423 = 0.0000 mm³` B-Rep, capped `≤Ø20 mm` umbilical dome lid, turret-deck-anchored idlers inside rim-flush tapered base guards w/ `0.0000 mm³` exposed lid slot, cheek-walled elbow guard `+0.99 mm` 44T, anchored `J4` drum guard `2.18 mm` lug clearance @ `±100°`, outboard `+Y` guarded `J6` 3-gear bay w/ unobstructed `86.4 ≥ 84.6 mm` stroke, `J1` `18T→66T`, stock `9/15 mm` `3MGT`, output `AMT21` encoders) earned **unanimous Round-6 blind 3-seat `3/3 PASS` (`0 P0, 0 P1`)** on `SIM_SCREENING_ONLY` + Stage-2 pre-metal architecture ([`docs/concept_c_rev2_panel_audit.md`](docs/concept_c_rev2_panel_audit.md)): `83.3%` J1 / `69.2%` J2 / `57.7%` J3 / `78.1%` J4 hot util., 3D-eigenvalue `H3` PASS (`121.86 < 130 N` skull @ `0.15 m/s`), coaxial slip observer verified, `3/3` zero-weld tasks incl. `500 g` lift; Explainer `v9` queued (G6 drawings & G2–G15 bench OPEN). |
| **All-5 SmolVLA HF Zero-Weld** | **`87/106` (`82.1%`)** Rev 3.3f · **C-Rev2.6 Ablation** | [`docs/hf_corpus_20261201_tx101_report.md`](docs/hf_corpus_20261201_tx101_report.md): Rev 3.3f **`83/83` (`100.0%`)** rigid/articulated (`block 20/20`, `eye 18/18`, `ring 25/25`, `tool 20/20`) + `4/23` `cable` stock `G11-FTO`. Stage-2 C-Rev2.6 ablation ([`docs/concept_c_rev26_hf_dropin_screening.md`](docs/concept_c_rev26_hf_dropin_screening.md)): `2/83` inside cramped SO-101 wood arena (`Ø272 mm` saucer hits `wall_left` at `18.8 mm`) → **`54/83` (`20/20` block, `18/18` eye)** open-bench (`r >= 145 mm`) → **`62/83`** w/ slim `4×14 mm` blades → **`73/83` (`88.0%`)** w/ compact `64 mm` gripper palm. |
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
