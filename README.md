# TX-101 — Personal Autonomous Robot (RC2 Physics-True Checkpoint)

**The PC of robotics. Personal Autonomous Robot.**

The goal of this hardware programme is a **durable, inexpensive, universally useful** robot — a machine that entrepreneurs can assemble or buy at a reasonable price and put to work across many applications, positioned the way the PC enabled the internet revolution and the iPhone enabled the mobile revolution.

**TX-101 is the programme's first artifact**, not the whole claim: an open, physics-verified 6-DOF robot-arm station in the SO-101 kinematic class whose primary drivetrain uses three coaxial timing belts instead of disposable servo gearboxes.

---

## Explainer Video & Photorealistic CAD Preview

[![Watch zk0.bot · Autonomous Personal Robots — TX-101 Rev 3.3f 360° X-Ray Action & 7-Task Benchmark (12:49)](https://img.youtube.com/vi/RFM8nTwRLG0/maxresdefault.jpg)](https://youtu.be/RFM8nTwRLG0)

Click the preview above to watch the **[12:49 zk0.bot Autonomous Personal Robots — TX-101 Rev 3.3f 360° X-Ray Action & 7-Task Benchmark](https://youtu.be/RFM8nTwRLG0)** — *"Open source for everyone to build the next robotics startup in their garage."* Features a **2-minute (`120 s`) Photorealistic-to-X-Ray Cycles/MuJoCo `4.2.0` 360° action showcase** across 6 challenging acts (flexible wire routing, fragile raw egg soft-close at `2.22 N/jaw`, `J5` `90°` brass hex-driver socket insert, `500 g` full-extension singularity at `479.8 mm` / `3.76 N·m` / `4.52×` FoS with **full 360° translucent X-ray orbit**, `8.5 N·m` human-bump compliant back-drive + `104.5 mm` occluded sweep rescue, and 3-block tower `1.1 mm` + **full 360° photorealistic hero turntable** showcasing Warren-truss cutouts & `zk0.bot` branding). Also covers `7/7` challenging zero-weld benchmark PASS, promoted `140/155/63.7 mm` RC2 (`6/6` strict PASS + `step4_fov` PASS), and `55/55` certified SO-101 drop-in (`26/35` zero-weld w/ helpers + `20/20` separated weld `cable_clip`). *(`SIM_SCREENING_ONLY` — physical bench gates `G2`–`G15` remain `OPEN`.)*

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
- **zk0 Org Repo Map (GitHub + Hugging Face):** **[`zk0bot/zk0/docs/REPO_MAP.md`](https://github.com/zk0bot/zk0/blob/main/docs/REPO_MAP.md)** — cross-org navigation map (links resolve once `zk0bot/zk0#185` merges).
- **Shared 3T OODA Asset Index (`zk0-asset-index-v1`):** **[`zk0bot/3t-ooda-assets`](https://huggingface.co/datasets/zk0bot/3t-ooda-assets)** (active, `sim-only` / `internal-bench`) — hosts `tx101_rc2@1.0.0`, chess sim-only parity report, and `SO-101` companion bundles (TX-101 hardware/design remains deliberately decoupled in this repo; physical TX-101 parity owed). Historical archive: **[`zk0bot/so101-popos-community-v3`](https://huggingface.co/datasets/zk0bot/so101-popos-community-v3)**. Org hub & collections: **[`huggingface.co/zk0bot`](https://huggingface.co/zk0bot)**.
- **AI / Policy Programme (deliberately separate repository):** **[`zk0bot/zk0`](https://github.com/zk0bot/zk0)** — hardware and AI model programmes remain decoupled by design: separate artefacts, separate review cadence, separate releases.

---

## Disclosure Policy

This repository ships only the clean, final, physics-verified RC2 design tree so engineers and builders can read, audit, and reproduce the design without wading through superseded revisions or raw drafting transcripts. Internal deliberations, superseded revisions, and raw review seat papers are kept out of this tree and preserved in a sealed archive committed by SHA-256 in [`PROVENANCE.md`](PROVENANCE.md). Upon concrete external verification challenge to any decision or derivation in this repository, the relevant scrubbed deliberation records may be published in a separate archive repository — never merged into `zk0bot/tx-101`.
