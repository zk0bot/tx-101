# TX-101 RC2 — Engineering Simplicity Analysis

**Scope:** Architectural simplicity, part-count discipline, control linearity, and explicit complexity boundaries across TX-101 RC2.

---

## 1. Mechanical & Kinematic Simplicity

- **Constant-ratio coaxial drive (`D1`, `D2`):** Every primary joint obeys a fixed linear ratio (`N_J1 = 3.0 · N_plan`, `N_total = 3.6 · N_plan`, coupling `c = 48T/72T = 2/3`) across the entire `±97°` elbow workspace. Unlike 4-bar linkages, there is no nonlinear Jacobian inversion, no transmission-angle collapse, and no interior branch-flip singularity.
- **Sheet-metal + commodity hardware (`F1`):** Primary links and turret plates are flat laser-cut `6061-T6` and press-brake bent `5052-H32` — zero multi-axis CNC billet milling, zero custom cycloidal/harmonic gearboxes, and zero proprietary servo protocols.
- **Zero-mesh simulation transparency (`PROVENANCE.md`):** Every RC2 MuJoCo XML model (`simulation/model_*.xml`) uses pure primitive geometry with zero third-party meshes, enabling deterministic, bit-identical first-principles verification by any independent reviewer.
- **Passive, rigid belt tensioning (`F2`, `ADR-002`):** Replacing spring-loaded auto-tensioners with a rigid locked jackscrew/eccentric idler eliminates dynamic tensioner oscillation, multi-part spring hardware, and compliance corruption in firmware diagnostics.
- **Deferred complexity (`D6`):** Gravity compensation is deliberately omitted unless the **G3** `45 °C` bench soak pushes J2 winding temperature above `105 °C`.

---

## 2. Electrical & Control Simplicity

- **Single `24 V` motor bus + hardware-pin drivers (`E1`, `E5`):** All 6 axes share a regulated `24 V ± 5%` bus and hardware-pin `DRV8873HPWPR` H-bridge drivers (the SPI `DRV8243SQDGQRQ1` variant is explicitly banned to avoid unnecessary bus complexity on motor power stages).
- **Single-MCU 6-axis architecture (`E3`):** One `STM32G474RE`-class microcontroller (or TI LaunchPad + counter ICs) handles all 6 quadrature counters, RS-485 absolute encoder polling (`AMT21`), motor-space parallelogram current clamping (`E2`), and safety interlocks.
- **Clean local tactile wiring (`Gp3`, `P-4`):** Using the `LPS28DFW` `SA0` address pin (`0x5C`/`0x5D`) lets 10 taxels (`5 × 2`) fit cleanly on 5 channels of a single off-the-shelf `TCA9548A` I²C mux, while mounting the mux and `LDT0-028K` piezo comparator on a tiny wrist daughter PCB eliminates sensitive analog runs across the `320.0°` J5 roll joint.
- **Analytical material separation (no ML required for tactile safety):** The `LPS28DFW` Mode-2 + piezo + `IPROPI` stack separates cloth, egg, and rigid cup directly on calibrated physical force-vs-closure slopes and contact transients (`6.69–10.69` Mahalanobis distance in simulation), avoiding per-finger cameras or neural force inference.

---

## 3. Where Complexity Is Deliberately Retained (and Bounded)

RC2 refuses false simplicity where physics demands real hardware:

1. **Dual encoders on `J1–J3` (`S1`, `S5`):** Joint-side `AMT21` absolute encoders + motor-shaft incremental encoders add wiring and rear-shaft stack-up (**G2 / G10**), but eliminate blind homing after power loss and enable exact decoupled belt-slip detection (`r2`, `r3`).
2. **Active regenerative bus clamping (`E5`, `P-1`, `P-2`):** Adding a `28–30 V` active MOSFET brake-chopper, `≥ 4,700 µF` bulk bank, `SMCJ26A`, and force-guided E-stop relay topology adds PCB area and **G15** oscilloscope testing, because omitting it destroys `40 V`-rated drivers (`47.9 V` spike at `0.86 J / 1,000 µF`).
3. **Software compatibility layer (`SW1`, OPEN GATE G7):** Mechanical SO-101 link matching does not confer LeRobot compatibility automatically. A dedicated `Robot` subclass, `MotorCalibration` semantics, LeRobotDataset v3.0 exporter, and GR00T `v3 → v2` converter + `modality.json` are explicit software deliverables requiring a named owner before build sign-off (**G7**).
