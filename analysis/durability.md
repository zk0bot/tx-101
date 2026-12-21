# TX-101 RC2 — Durability, Thermal & Safety Margin Analysis

**Scope:** Quantitative mechanical, belt, thermal, electrical, tactile, and crash-safety margins verified in the RC2 physics campaign (`MuJoCo 4.2.0`), together with every durability gate that only physical bench testing can close.

---

## 1. Drivetrain & Belt Durability Margins

- **Whole-task belt differential load (`simulation/branch_results.json`):** Across all six verified task runs (`Branches A/B/C × μ = 1.2 / 0.5`), peak belt differential tension `ΔT` stays at **`64.4–82.1 N`** (`J2`) and **`95.4–96.0 N`** (`J3` inner) — leaving `2.3×–4.7×` headroom below the torque-cap screening bands (`189–223 N` J2; `378–446 N` J3 inner at `τ ∈ [6.5, 7.67] N·m`).
- **Open-belt torque sharing (`D3`):** Locking open-belt routing prevents the `2.54×` M2 current (`6.47×` copper loss) penalty of crossed routing, directly protecting both belt fatigue life and J2 motor insulation life.
- **Brush life estimate (baseline audit):** Brushed PMDC motor brush life in the baseline duty audit converts to **`~8–12 months`** under sustained station operation (exact SKU brush life and `45 °C` wear curve close in **OPEN GATE G3**).
- **Belt life & rupture gate (`S4`, OPEN GATE G12):** Absolute tight-side tension (`T0 + ΔT/2`), elastic belt stretch, `J3` inner-belt cord tensile margin against the `446 N` torque-cap peak, and empirical `Δ(dθ/dτ)` / chirp replacement thresholds are **bench-only** deliverables in **G12** (Track-A single-axis locked-idler endurance).

---

## 2. Thermal Margins (Motors & Drivers)

- **Whole-task simulation (`H4`, `55 °C` ambient basis):**
  - **Branch A (`50.4:1`, default):** `Tj_peak = 57.59 °C`, `max I_rms / I_cont = 0.201` (peak task currents `M1 0.386 A / M2 0.599 A / M3 0.643 A`; clamp never engages).
  - **Branch B (`86.4:1`):** `Tj_peak = 58.36 °C`, `max I_rms / I_cont = 0.301` (`M1 0.483 A / M2 0.732 A / M3 0.699 A`).
  - **Branch C (`176.4:1`):** `Tj_peak = 57.44 °C`, `max I_rms / I_cont = 0.191` (`M1 0.448 A / M2 0.625 A / M3 0.344 A`).
- **Sustained worst-case driver clamp (`E1`):** At continuous `3.00 A` in `55 °C` ambient air, **`DRV8873HPWPR`** (`150 mΩ`, `RθJA = 27.8 °C/W`) operates at **`Tj = 111.3 °C`** (`13.7 °C` below the `125 °C` design ceiling and `38.7 °C` below the `150 °C` operating max). As-laid-out carrier PCB `RθJA ≤ 35 °C/W` closes in **OPEN GATE G8**.
- **Motor continuous thermal soak gates (`G3`, `G13`, `D6`):** Physical `45 °C` coupled continuous thermal soaks must hold motor windings **`< 105 °C`** on `J1–J3` (**G3**) and `J4–J6` (**G13**, absorbing `J4` `≥ 1.065 N·m` bare / `1.1483 N·m` full-dress hold). Exceeding `105 °C` on `J2` triggers the **D6** gravity-compensation revisit.

---

## 3. Electrical Surge & Regenerative Survivability (`E5`, `P-1`, `P-2`)

- **Confirmed hazard mitigated:** Without active clamping, `0.86 J` of emergency deceleration energy into `1,000 µF` reaches `47.9 V`, destroying `40 V`-rated drivers.
- **RC2 survival architecture:** `≥ 4,700 µF` (`≥ 50 V`) bulk capacitance (bounds `1.45 J` regen to `34.5 V` alone) + active `28–30 V` MOSFET brake-chopper (`28.0–28.5 V` turn-on, `< 33 V` ceiling) + `SMCJ26A` fast-spike backup (`< 15 A`), permanently connected downstream of the E-stop power-cut relay.
- **Open verification (`G15`):** Bench oscilloscope proof under full-speed emergency deceleration and E-stop relay drop (`V_bus < 33 V`, `0.4–0.9 V` chopper/TVS separation, `< 5%` rail droop on hot-swap) must close **before any powered motion above `1.4 rad/s`**.

---

## 4. Tactile & Mechanical Impact Durability

- **Barometric pad robustness (`Gp3`):** Vacuum-potted silicone MEMS barometer pads are mechanically immune to normal grasp impacts (TakkTile literature documents survival under direct `25 lb` loads and blunt strikes) and operate with `12.35×` more pressure headroom (`3,046.75 hPa` Mode 2) than `LPS22HB`.
- **Quantified tactile failure modes (`simulation/SIM_VERIFICATION.md` §4):**
  1. Stiff-contact sensor lag (`200 Hz / 20 ms`): true per-finger force peaks at `13.18 N` (mean `5.57 N`) on rigid cup (`k ≈ 166 N/mm`) while the force estimate reads `≤ 2.54 N`.
  2. Elastomer transfer under-read: `α_true = 0.10` vs `α_assumed = 0.35` drives egg true force to `≈ 8.8 N` (`P(fracture) = 1.00`).
  Both require **OPEN GATE G11** physical `α`/`k`/`μ` calibration and `≥ 60` consecutive zero-fracture egg grasps (`≲ 5%` upper fracture bound at 95% confidence).
- **Holding brake margin (`B1`, `G2`):** Coupled opposing hold `5.90 N·m` conservative / `9.69 N·m` backdrive (`≥ 2.8×` static gravity margin; M3 brake limiting; single-axis `9.8 / 16.2 N·m`).
- **Crash & bumper durability (`B4`, `B5`, `G9`):**
  - Branch A screening: `244.33 N` coast / `258.63 N` driven (taper) / `287.60 N` legacy no-taper at `6.2 rad/s`; `51.75 N` at `1.4 rad/s`.
  - Compliant bumpers enforce `A_eff ≥ 1.20 cm²` on chest-reachable edges (`287.6 / 240`) with zero exposed `0.100"` edges; `6.2 rad/s` is strictly guarded-cell-only pending **OPEN GATE G9** biofidelic compliant testing.
