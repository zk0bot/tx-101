# TX-101 RC2 — Maintainability & Field Serviceability Analysis

**Scope:** Field repair workflows, preventive maintenance, autonomous health diagnostics, calibration recovery, and spare-parts discipline strictly grounded in RC2 (`DESIGN.md` §§2, 5, 6, 8, 9).

---

## 1. Field Mechanical Serviceability

- **Split side-access belt replacement (`F2`):** Enclosed belt runs are protected by Viton V-ring sealed split covers with a dedicated split side-access plate so technicians can inspect or replace `HTD-3M-324` belts in the field without full arm disassembly.
- **Repeatable belt re-tensioning (`F2`, `S4`):** Locked jackscrew/eccentric idlers are tensioned to a logged acoustic-frequency target (`f₁ = (1/2L) · √(T/λ)`) at assembly, verified after a `24–48 h` run-in, and checked non-invasively thereafter via the parked-pose chirp resonance self-test.
- **Modular wiring harness (`W1`, `P-4`):** Two keyed locking trunk bundles (`24 V` switched motor power; shielded `5 V` encoder/home-flag lines) prevent mis-mating during service. High-flex `J5` wrist cables terminate at a local wrist/gripper daughter PCB so gripper/pad swaps do not disturb the main arm harness.
- **Replaceable tactile pads (`Gp3`):** Vacuum-cast `Dragon Skin 10 NV` silicone pads over the `LPS28DFW` taxel PCBs are field-replaceable wear assemblies; one `$40.12` (`2 lb`) trial silicone unit casts dozens of replacement pads.
- **Zero-tool lead-through calibration (`Gp1`, `G5`):** Because `J6` uses a backdrivable planetary revolute jaw rather than a self-locking worm, operators can move the jaw by hand during LeRobot calibration and setup.

---

## 2. Autonomous Diagnostics, Calibration & Power-Loss Recovery

- **Zero-homing power-loss recovery (`S1`, `S2`, `S5`):** Joint-side `AMT21` RS-485 absolute encoders on `J1–J3` retain true joint angles across power cycles and battery swaps without manual re-homing. Keep-alive ideal-diode OR-ing (`B6`) maintains compute, brake bus, and encoder/controller rails continuously during battery hot-swaps. Formal recovery procedures including `J4–J6` power-loss behaviour close in **OPEN GATE G10**.
- **Exact decoupled belt-slip detection (`S3`):** Firmware continuously evaluates:
  - `r2 = q2_abs − θ_m2 / N2`
  - `r3 = q3_abs − (θ_m3 / N3 − (2/3) · q2_abs)`
  Any tooth jump or slip triggers automatic dataset episode quarantine rather than silently corrupting collected trajectories (**OPEN GATE G12**).
- **Predictive belt replacement (never run-to-failure, `S4`):** Combined `Δ(dθ/dτ)` stiffness trending, chirp resonance shift, and power-up deadband/zero-drift checks feed a bounded compensation zone with a hard flag-and-stop-certifying threshold derived from Track-A endurance testing (**OPEN GATE G12**).
- **Self-calibration suite (`S3`, `G12`):** Low-energy touch-off commissioning (`≤ 0.5–0.8 A`, `≤ 0.2 rad/s`, restricted to commissioning/fault recovery) plus AprilTag fiducial kinematic calibration and per-grasp open-air tactile auto-tare (`Gp3`).

---

## 3. Spares & Fleet Maintenance Readiness

- **Minimum credible field spares kit (BOM audit):** One spare primary motor (`~$84–$86` IG-42 class; Branch A SKU price **OPEN GATE G3**), one spare encoder (`~$31+` class; `AMT21` SKU price **OPEN GATE G10**), spare `DRV8873HPWPR` driver ICs (order 10 pcs for 6 slots), and spare `HTD-3M-324` belts — minimum `~$115–$120+` spares allowance.
- **Open maintainability items:**
  - **G2:** Verify mechanical service clearance of the rear-shaft spring-applied brake + `S1` motor-shaft encoder stack-up.
  - **G6:** Confirm field wrench/tool access to the locked jackscrew idler and split side-access plate in production CAD.
  - **G12:** Establish exact PM inspection interval for the `J3` inner belt and quantitative re-tension / replacement thresholds from Track-A bench endurance.
