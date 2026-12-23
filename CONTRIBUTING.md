# Contributing to TX-101

Thank you for helping build **TX-101** — an open, physics-verified **Personal Autonomous Robot** arm station under **Apache-2.0**.

> **Status reminder:** TX-101 RC2 (`rc2-physics-true-2026-12-20`) is a **design release candidate**, not a build release. Simulation checks never substitute for physical bench measurements. Open hardware gates (`G2`–`G15`) remain explicitly tracked in [`DESIGN.md`](DESIGN.md) and [`BOM.md`](BOM.md).

---

## 1. 60-Second Guest Setup & Verification

You do not need any paid software, GPUs, or hardware to audit the RC2 physics record.

```sh
git clone https://github.com/zk0bot/tx-101.git
cd tx-101

# Pure-stdlib integrity check (works before installing any packages)
python3 simulation/verify_repro.py --manifest-only

# Create a single shared virtual environment (standard venv or uv)
python3 -m venv .venv && source .venv/bin/activate
# (or with uv: uv venv .venv && source .venv/bin/activate)

# Exact engine match to the certified RC2 outputs (Apache-2.0 / BSD)
pip install "mujoco==4.2.0" numpy

# Fast guest spot check (< 30 s): manifest + 12/12 XMLs + Branch A mu=1.2 task run
python simulation/verify_repro.py

# Complete suite: adds mu calibration, all 6 task runs, and 792-trial tactile battery
python simulation/verify_repro.py --full
```

`simulation/verify_repro.py` runs simulations inside a temporary directory and never modifies tracked files or leaves stray outputs in your working tree.

### Optional: Open-Source Parametric CAD Stack (Gate `G6`)

For contributing structural plates, bent channels, covers, mounts, or bumpers, stick to permissive Python CAD libraries so every contributor can rebuild `.STEP`/`.DXF`/`.STL` artifacts from source:

```sh
pip install "build123d==0.12.0" "ezdxf==1.4.4" "trimesh==5.1.1" "manifold3d==3.5.4"
```

---

## 2. Shared-Clone `git worktree` Best Practices (No Duplicate Clones)

If you work on multiple PRs or run independent clean-state verification alongside active development, **prefer `git worktree` over making multiple full clones**:

- **Keep one primary clone permanently on clean `main`:**
  ```sh
  git fetch origin --prune && git checkout main && git pull --ff-only origin main
  ```
- **Create a lightweight linked worktree per PR or verification pass:**
  ```sh
  git worktree add -b feat/your-topic ../tx-101-your-topic origin/main
  ```
  Linked worktrees share the single `.git` object store, keep disk footprint minimal, prevent accidental commits on `main`, and let you compare or verify branches side by side in separate terminals.
- **Avoid checking out the same branch in two worktrees** (Git enforces this to prevent conflicting index states).
- **Clean up immediately once pushed or merged:**
  ```sh
  git worktree remove ../tx-101-your-topic
  git worktree prune
  ```
- **Reuse one virtual environment** across worktrees rather than duplicating multi-hundred-MB Python installs.

---

## 3. Where Contributors Can Help Right Now

TX-101 keeps **Branch A (`50.4:1`)** as the sole physics-passing default motor branch. Respect all `DO-NOT-BUY` bans in [`BOM.md`](BOM.md) before proposing parts or edits.

### Ready for Remote / Software / CAD Contributions (No Hardware Needed)

| Gate / Area | High-Leverage Contribution |
|---|---|
| **Reproducibility** | Keep `simulation/verify_repro.py` green; help extract standalone pre-RC2 helper dependencies noted in `README.md` (`spot_t3t5.py`, `gen_rc2_xml.py`). |
| **`G6` (CAD & DFM)** | Parametric `build123d` `6061-T6` flat plates, `5052-H32` bent U-channels (`F3` fold relief), open-belt `HTD-3M-324` locked jackscrew idler, `12°` down-tilted front camera mount, low-inertia wrist-camera mount + cable relief, `A_eff ≥ 1.20 cm²` bumpers, `.STEP`/`.DXF` exports. |
| **`G7` (Software)** | LeRobot `Robot` subclass skeleton, decoupled kinematics (`θ_m2`, `θ_m3`, slip residuals `r2`/`r3`), `E2` parallelogram current clamp, and simulation tests. |
| **`G8` / `G15` (Pre-Bench EE)** | `DRV8873HPWPR` carrier PCB thermal/layout review (`RθJA ≤ 35 °C/W`) and `28–30 V` active brake-chopper + `SMCJ26A` + `≥ 4,700 µF` SPICE/schematic review. |
| **`G4` / `G10` (Sourcing)** | In-stock NC latching E-stop + dual-channel `24 V` force-guided relay table; `AMT21` + cable stock verification with primary distributor links. |

### Physical Bench Gates (Hardware Evidence Required — Do Not Mark Closed From Sim)

- **`G3`** *(Critical Path #1)*: Branch A motor SKU datasheet, 4-wire Kelvin `R_m`, `Ke`, `I₀`, locked-rotor torque, `45 °C` coupled soak (`< 105 °C`), gearhead shock/backlash.
- **`G2`**: Spring-applied `J2/J3` holding brake SKU, datasheet proof, and rear-shaft encoder stack-up.
- **`G9`**: ISO/TS 15066 compliant-proxy impact measurement (`≥ 1 kHz`).
- **`G11`**: `LPS28DFW` + `Dragon Skin 10 NV` pad casting, `α`/`k`/`μ` calibration (`0.05–15 N`), `1 ms` piezo ISR, `≥ 60` egg grasps.
- **`G12`**: Locked-idler Track-A belt endurance, acoustic `T0` / chirp thresholds, injected-slip quarantine.
- **`G13`**: `J4–J6` motor/gearhead SKU freeze, `45 °C` thermal soak, dual force band (`≥ 11.04 N/pad` @ `μ = 0.5` & `2–3 N/pad` egg).
- **`G14`**: Assembly-complete MuJoCo sign-off on frozen `G3`/`G8`/`G13` parameters + measured backlash deadband.
- **`G15`**: Oscilloscope proof (`V_bus < 33 V`, `0.4–0.9 V` chopper/TVS separation, `< 5%` hot-swap droop).

---

## 4. Licence & Clean-Tree Rules

- **Permissive licences only:** Contributions to `zk0bot/tx-101` are licensed under **Apache-2.0** ([`LICENSE`](LICENSE)). Static viewer assets use **MIT** / **ISC** / **Apache-2.0**; companion media in [`zk0bot/tx-101-media`](https://huggingface.co/datasets/zk0bot/tx-101-media) uses **CC BY 4.0**.
- **Do not vendor copyleft files, third-party meshes, or URDFs** in this repository.
- **Keep the tree clean and public-safe:** No local filesystem paths, credentials, tokens, private IP addresses, internal machine hostnames, or unverified marketing claims.
- **Terminology:** Use **Personal Autonomous Robot** / **Autonomous Personal Robots**.

---

## 5. Pull Request Checklist

1. Branch off up-to-date `origin/main` in a linked `git worktree` (keep PRs small and single-purpose).
2. Run `python simulation/verify_repro.py` (or `--full` if simulation models or scripts changed) and confirm exit code `0`.
3. Update [`CHECKPOINT.md`](CHECKPOINT.md) SHA-256 entries for every added or modified file (keep the media cross-check table intact), then confirm:
   ```sh
   python3 simulation/verify_repro.py --manifest-only
   ```
   (or on POSIX shells: `grep -E '^[0-9a-f]{64}  ' CHECKPOINT.md | sha256sum -c -`).
4. Cite primary datasheets or reproducible script outputs for every quantitative claim. Do not invent SKUs, stock counts, or point prices.
5. **Independent verification before merge:** Every PR changing engineering claims, simulation files, or manifests is verified independently from a clean checkout before merge.
