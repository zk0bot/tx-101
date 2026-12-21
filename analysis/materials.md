# TX-101 RC2 — Materials & Structural Analysis

**Scope:** Structural alloys, belt cord and elastomer materials, sealing components, tactile pad elastomers, and impact-bumper contact requirements grounded strictly in the RC2 specification ([`DESIGN.md`](../DESIGN.md)) and simulation record.

---

## 1. Structural Alloys (`F1`)

RC2 splits primary frame alloys by manufacturing process so every part is laser-cut or press-brake bent using commodity US job-shop processes without CNC billet machining:

- **Turret & flat structural plates — `6061-T6` aluminum (`0.100"` / `0.187"`):** High yield strength and stiffness for flat bearing housings and motor-mounting plates. Kept strictly flat because `6061-T6` cracks under standard press-brake bending (confirmed by SendCutSend manufacturing rules).
- **Bent arm links & wrist clevises — `5052-H32` aluminum (`0.100"`):** Formable marine/sheet-metal alloy engineered for clean tight-radius press-brake bending into boxed U-channels without cracking, providing closed-section torsional stiffness around the coaxial belt runs.
- **Mass & inertial accounting:** All primary links, motor assemblies, wiring harness (`W1`), and camera mounts (`W2`) are carried in the MuJoCo 4.2.0 inertial model (`simulation/model_A_mu1p2_level.xml`, etc.). Exact production wall thicknesses and fold relief (`≈ −0.10 mm` self-touch at `+97°` fold) close in **OPEN GATE G6**.

---

## 2. Timing Belts & Backup Capstan Media (`F2`, `D7`)

- **Primary drive belts (`HTD-3M-324`):** Specified as **Gates GT3-class HNBR** or **Kevlar-PU** cords (near-zero-stretch tensile members) operating at `116 mm` center distance (`322.28 mm` exact loop, `1.72 mm` locked jackscrew take-up).
  - **Load demand:** Whole-task differential tension stays `≤ 96.0 N`; peak torque-cap screening bands reach `189–223 N` (`J2`, `72T`, `r = 34.38 mm`) and `378–446 N` (`J3` inner, `36T`, `r = 17.19 mm`).
  - **Open material gate (`G12`):** Cord-tensile margin against the `446 N` J3 inner-belt peak and empirical elastic stretch under Track-A cyclic loading must be verified on the bench.
- **Bench-backup capstan cable (`D7`, non-primary):** `1/16"` `7×19` MIL-DTL-83420 galvanized carbon-steel cable (`D/d = 28.9`, `SF = 7.53×`). Dyneema was explicitly rejected for primary capstan service.

---

## 3. Sealing, Wiring & Environmental Protection (`F2`, `W1`, `P-4`)

- **Rotary & cover seals:** **Viton V-rings** paired with sealed split belt covers and double-sealed ball bearings (`6808-2RS` turret pair, `F688-2RS` joint/idler bearings) protect belts and pulleys against shop dust (`μ = 0.5` dusty operating scenario). Full IP54 enclosure verification is an **OPEN GATE G6/G8** item.
- **High-flex wrist cabling (`P-4`):** The `J5` roll axis spans **`320.0°`** (`−157°..+163°`). Wiring crossing `J5` specifies **shielded high-flex fine-strand silicone or PTFE jacketed cable** with strain-relieved service loops, keeping raw high-impedance piezo leads completely off the moving axis via the distal wrist daughter PCB.

---

## 4. Tactile Pad Elastomers & Contact Friction (`Gp3`, `G11`)

- **Potting elastomer:** Vacuum-cast **Smooth-On Dragon Skin 10 NV** (Shore 10A platinum-cure silicone, `3–4 mm` thickness) over the `5 × 2` `LPS28DFW` barometric taxel array.
- **Why Shore 10A silicone:** Provides compliant load spreading across all 5 taxels per finger (preventing premature localized saturation while keeping fragile egg contact pressure `< 0.25 N/mm²`) and extreme mechanical durability (barometric potted pads in this family survive direct impact shocks in published TakkTile literature).
- **Explicitly UNMEASURED material parameters (OPEN GATE G11):**
  - Elastomer pressure-transfer efficiency **`α`** (swept `0.10–0.65` in simulation; under-read `α_true = 0.10` vs `α_assumed = 0.35` causes `P(egg fracture) = 1.00` — must be bench-calibrated).
  - Pad contact stiffness **`k`** (swept in simulation).
  - True pad-on-crate friction coefficient **`μ`** across clean and dusty conditions (simulation verified `μ_eff = 1.175–1.206` design and `0.491–0.517` dusty; **G11** fixes physical `μ` and restates the `≥ 11.04 N/pad` squeeze requirement).

---

## 5. Impact Bumper Materials & Geometry (`B4`, `G9`)

- **Governing screening input:** `287.60 N` rigid-deck driven impact peak at `6.2 rad/s` (`102.7%` of the ISO/TS 15066 `280 N` blunt transient ceiling).
- **Geometric requirement:** Compliant bumpers must guarantee effective contact area **`A_eff ≥ 1.20 cm²`** on all chest-reachable edges (`287.6 / 240`), `≥ 0.5–1.0 cm²` elsewhere, and **zero exposed `0.100"` sheet-metal edges**.
- **Open material gate (`G9`):** Exact bumper elastomer durometer/thickness and compliant pressure/force attenuation (`≥ 1 kHz` biofidelic proxy measurement) are **OPEN GATE G9** deliverables.
