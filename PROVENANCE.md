# Provenance, Licence Audit & Archive Commitment — TX-101 RC2 Checkpoint (`2026-12-20`)

**Rule applied:** Only permissively licensed artefacts, in and out. Every file in this repository is licensed under **Apache-2.0** ([`LICENSE`](LICENSE)). Companion renders, videos, camera-FOV stills, and procedural textures live in the Hugging Face dataset **[`zk0bot/tx-101-media`](https://huggingface.co/datasets/zk0bot/tx-101-media)** under **CC BY 4.0**.

---

## 1. Input & Dependency Licence Audit

| Artefact | Origin | Licence | Disposition |
|---|---|---|---|
| **MuJoCo 4.2.0** (Python package) | Google DeepMind | Apache-2.0 | External runtime dependency for `simulation/` (`pip install "mujoco==4.2.0"`). Not vendored in git. |
| **`@mujoco/mujoco` 4.2.0** (ESM + WASM) | Google DeepMind | Apache-2.0 | Bundled in static `viewer/assets/` (`mujoco-*.wasm`, SHA-256 `669b7978dacb5b958e9dcacf5fd4b89993538122179dec818dbee8afd436f44a`) under Apache-2.0 terms. |
| **three.js 0.187.0** | three.js contributors | MIT | Bundled in static `viewer/assets/index-*.js`. |
| **React / ReactDOM 19.2.5** | Meta | MIT | Bundled in static `viewer/assets/index-*.js`. |
| **lucide-react 0.556.0** | Lucide contributors | ISC | Bundled in static `viewer/assets/index-*.js`. |
| **Tailwind CSS 4.1.13** | Tailwind Labs | MIT | Build-time CSS generator for `viewer/assets/index-*.css`. |
| **TX-101 RC2 design docs, ADRs, analyses** | zk0 hardware programme | Apache-2.0 | Included (`README.md`, `DESIGN.md`, `DECISIONS.md`, `analysis/`). Original work product. |
| **RC2 MuJoCo XML models, scripts & JSON results** | zk0 hardware programme | Apache-2.0 | Included (`simulation/`). Pure primitive-geometry models containing **zero third-party mesh, CAD, or URDF files**. |
| **Certified stills & x-ray video** (`tx101-rc2-iso`, `tx101-rc2-belt-closeup`, `tx101-rc2-xray.mp4`) | zk0 hardware programme (MuJoCo 4.2.0 renders) | CC BY 4.0 | Canonical copies live in Hugging Face `zk0bot/tx-101-media`; static viewer build bundles the 3 viewer assets inside `viewer/assets/` (plus stable poster alias `viewer/poster-iso.png`) for zero-external-fetch static hosting. |
| **SO-101 / LeRobot** | TheRobotStudio / Hugging Face | Apache-2.0 (their projects) | **Referenced only, not included.** No SO-101 CAD, mesh, firmware, or code files ship in this repository. |
| **Proprietary hosted-viewer scaffold** | Third-party hosted platform | Proprietary | **EXCLUDED.** Replaced completely with a self-contained static bundle using only permissive open-source dependencies (`Apache-2.0`, `MIT`, `ISC`). |

---

## 2. Explicit Exclusions (Clean Final-Design Tree Policy)

To keep `zk0bot/tx-101` concise, readable, and strictly scoped to the verified final RC2 hardware design, the following internal and superseded materials were **deliberately excluded** from this repository (verified `0` present):

| Excluded Category | Reason for Exclusion |
|---|---|
| **Rev 2.0 design documents** | Superseded 4-bar design; quantitative rejection recorded in [`DECISIONS.md`](DECISIONS.md). |
| **RC1 design section & correction addenda** | Superseded by reconciled RC2 + Patch Addendum (`P-1`–`P-5`); root causes preserved in [`DECISIONS.md`](DECISIONS.md). |
| **Raw panel seat papers & blow-by-blow deliberations** | Internal drafting transcripts; final verified numbers and open gates are consolidated in [`DESIGN.md`](DESIGN.md) and [`analysis/`](analysis/supply-chain.md). |
| **4-bar linkage design study (`simulation/analysis/`)** | Superseded trade study; quantitative rejection metrics preserved in [`DECISIONS.md`](DECISIONS.md). |
| **V3 exam & legacy assembly exam history (`simulation/task/`, `simulation/assembly/`)** | Superseded pre-RC2 simulation campaigns; regression anchor verification is recorded in [`simulation/SIM_VERIFICATION.md`](simulation/SIM_VERIFICATION.md). |
| **AI / policy / training-factory programme records** | Deliberately decoupled from hardware; AI programme artefacts belong in [`zk0bot/zk0`](https://github.com/zk0bot/zk0). |
| **Internal run logs, local paths, hostnames & tooling identifiers** | Scrubbed (`0` hits verified across all shipped files) for clean public reproducibility. |

---

## 3. Cryptographic Commitment to the Sealed Internal Archive

The complete 139-file internal RC2 checkpoint archive (including all raw panel seat papers, deliberation records, RC1/RC2 drafting diffs, and pre-RC2 simulation records from which this clean tree was distilled) is sealed and cryptographically committed as:

- **Sealed Archive Filename:** `tx101_checkpoint_staged_20261220.tar.gz`
- **Exact Byte Size:** `6,540,904` bytes
- **SHA-256 Commitment:** `2567d8d196473fdd7a2d3f8f8da65bb590f36e8ee5e7532fd5641072951ac9ff`

---

## 4. On-Demand Scrubbed Disclosure Policy

Internal deliberations stay out of `zk0bot/tx-101` so this repository remains an unencumbered final-design engineering tree. Should a concrete external verification challenge arise regarding any calculation, gate, or design decision in this checkpoint, the relevant scrubbed deliberation records from the sealed archive committed above may be released in a **separate scrubbed archive repository** — never merged into `zk0bot/tx-101`.

---

## 5. Publication Hygiene Edits

Simulation reports copied into `simulation/` (`PHYSICS_TRUE_REPORT.md`, `SIM_VERIFICATION.md`, `RENDER_REVERIFICATION.md`, `OBJECTIVE.md`, `render/RENDER_NOTES.md`) were scrubbed only of local temporary filesystem paths and internal reviewer/platform names; **zero numerical outputs, physics constants, XML geometries, or JSON metrics were altered.** All shipped file hashes are recorded in [`CHECKPOINT.md`](CHECKPOINT.md).
