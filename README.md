# TX-101 — Personal Autonomous Robot (RC2 Physics-True Checkpoint)

**The PC of robotics. Personal Autonomous Robot.**

The goal of this hardware programme is a **durable, inexpensive, universally useful** robot — a machine that entrepreneurs can assemble or buy at a reasonable price and put to work across many applications, positioned the way the PC enabled the internet revolution and the iPhone enabled the mobile revolution.

**TX-101 is the programme's first artifact**, not the whole claim: an open, physics-verified 6-DOF robot-arm station in the SO-101 kinematic class whose primary drivetrain uses three coaxial timing belts instead of disposable servo gearboxes.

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

---

## Repository Map (Clean Final-Design Tree)

| Path | Contents |
|---|---|
| [`DESIGN.md`](DESIGN.md) | Complete final RC2 specification as physics-verified (three-belt coaxial drivetrain, locked jackscrew idler, `DRV8873HPWPR` + protected 24 V bus, `LPS28DFW` + `LDT0-028K` tactile stack, revolute jaw, Branch A default + B/C alternatives, BOM, Gates `G1`–`G15`). |
| [`BOM.md`](BOM.md) | Standalone purchasable line-item Bill of Materials separating `BENCH-FIRST` / `BUY` lines from `NOT YET FROZEN` gated items (`G2`–`G15`), enforcing Branch A default vs Branch B/C `ALTERNATE - DO NOT BUY` and explicit `DO-NOT-BUY` bans. |
| [`DECISIONS.md`](DECISIONS.md) | Dated ADR index, quantitative root-cause records for every load-bearing RC2 decision, one-line Eliminated Alternatives, and 3–5 line Quantitative Rejection Cards with Re-open Triggers. |
| [`analysis/`](analysis/supply-chain.md) | Deep-dive engineering analyses grounded strictly in the RC2 record: [`supply-chain.md`](analysis/supply-chain.md), [`materials.md`](analysis/materials.md), [`simplicity.md`](analysis/simplicity.md), [`maintainability.md`](analysis/maintainability.md), [`durability.md`](analysis/durability.md). |
| [`simulation/`](simulation/OBJECTIVE.md) | Complete independent MuJoCo 4.2.0 verification package: [`verify_repro.py`](simulation/verify_repro.py) (one-command read-only verifier), all 12 RC2 XML models, task/crash/tactile/calibration/FOV runners, certified `branch_results.json` and trajectories, [`PHYSICS_TRUE_REPORT.md`](simulation/PHYSICS_TRUE_REPORT.md), [`SIM_VERIFICATION.md`](simulation/SIM_VERIFICATION.md), and [`RENDER_REVERIFICATION.md`](simulation/RENDER_REVERIFICATION.md). |
| [`viewer/`](viewer/index.html) | Self-contained static WebAssembly live MuJoCo 4.2.0 viewer (`index.html` + `assets/` including certified still posters and x-ray video; zero server or external runtime calls). |
| [`CONTRIBUTING.md`](CONTRIBUTING.md) | Guest onboarding guide, `git worktree` best practices, permissive CAD setup, open gate table, and PR checklist. |
| [`CHECKPOINT.md`](CHECKPOINT.md) | Freshly generated SHA-256 manifest of every file shipped in this repository, plus cross-check hashes for the Hugging Face media dataset. |
| [`PROVENANCE.md`](PROVENANCE.md) | Full licence audit, explicit exclusion list, cryptographic SHA-256 commitment to the sealed internal design archive, and disclosure policy. |
| [`LICENSE`](LICENSE) | Apache License 2.0. |

---

## First-Principles Independent Verification Path

Any independent reviewer can verify the RC2 physics record from scratch without modifying tracked files:

```sh
# 0. Verify file integrity before installing any packages (Python stdlib only)
python3 simulation/verify_repro.py --manifest-only

# 1. Install exact certified engine version (Apache-2.0 / BSD)
pip install "mujoco==4.2.0" numpy

# 2. One-command fast guest check (< 30 s): manifest + 12/12 XMLs + Branch A mu=1.2 task run
python simulation/verify_repro.py

# 3. Full suite: mu calibration + all 6 task runs + 792-trial LPS28DFW tactile battery
python simulation/verify_repro.py --full
```

You can also inspect or run the standalone simulation scripts individually (use a temp copy or `git worktree` if you want to keep `main` clean):

```sh
# Inspect the pre-run objective and pass/fail tolerances
cat simulation/OBJECTIVE.md

# Run individual physics scripts directly
python simulation/mu_calibration.py
python simulation/run_rc2_task.py
python simulation/tactile_battery_rc2.py

# Verify repository integrity against the checkpoint manifest (POSIX shells)
grep -E '^[0-9a-f]{64}  ' CHECKPOINT.md | sha256sum -c -
```

> **Note on two scripts with excluded pre-RC2 dependencies:** Certified outputs [`simulation/spot_t3t5_results.json`](simulation/spot_t3t5_results.json) and all 12 `simulation/model_*.xml` files are shipped and hash-verified. However, in a clean clone `simulation/spot_t3t5.py` currently imports `../mujoco_v3/run_exam.py` and `simulation/gen_rc2_xml.py` reads `../mujoco_assembly/assembly_model.xml` — both pre-RC2 baselines were excluded from the clean tree per [`PROVENANCE.md`](PROVENANCE.md) §2 and are queued for standalone extraction.

Compare your outputs directly against `simulation/branch_results.json`, `simulation/spot_t3t5_results.json`, `simulation/tactile_rc2_results.json`, [`simulation/PHYSICS_TRUE_REPORT.md`](simulation/PHYSICS_TRUE_REPORT.md), [`simulation/SIM_VERIFICATION.md`](simulation/SIM_VERIFICATION.md), and [`simulation/RENDER_REVERIFICATION.md`](simulation/RENDER_REVERIFICATION.md). Engine version matters: all certified outputs are **MuJoCo 4.2.0**.

To inspect the live interactive 3D viewer locally, serve `viewer/` with any static HTTP server (for example `python3 -m http.server -d viewer 8080`). Certified still poster path for website integration: [`viewer/assets/tx101-rc2-iso-e6p7xb0w.png`](viewer/assets/tx101-rc2-iso-e6p7xb0w.png) (and stable alias [`viewer/poster-iso.png`](viewer/poster-iso.png), matching Hugging Face `stills/rc2/still_iso_labelled.png`). See [`CONTRIBUTING.md`](CONTRIBUTING.md) for `git worktree` workflow guidance and open build-release gates.

---

## Licences & Cross-References

- **This repository (design docs, models, simulation scripts, static viewer bundle):** **Apache-2.0** ([`LICENSE`](LICENSE)).
- **Companion Media Dataset (renders, x-ray videos, camera-FOV stills, procedural textures, 39 files):** **CC BY 4.0** — **[`zk0bot/tx-101-media`](https://huggingface.co/datasets/zk0bot/tx-101-media)**.
- **Public Programme Site:** **[`zk0.bot`](https://zk0.bot)** (hardware section hosts the static `viewer/` export and certified poster).
- **AI / Policy Programme (deliberately separate repository):** **[`zk0bot/zk0`](https://github.com/zk0bot/zk0)** — hardware and AI model programmes remain decoupled by design: separate artefacts, separate review cadence, separate releases.

---

## Disclosure Policy

This repository ships only the clean, final, physics-verified RC2 design tree so engineers and builders can read, audit, and reproduce the design without wading through superseded revisions or raw drafting transcripts. Internal deliberations, superseded revisions, and raw review seat papers are kept out of this tree and preserved in a sealed archive committed by SHA-256 in [`PROVENANCE.md`](PROVENANCE.md). Upon concrete external verification challenge to any decision or derivation in this repository, the relevant scrubbed deliberation records may be published in a separate archive repository — never merged into `zk0bot/tx-101`.
