# TX-101 RC2 — First-Dollar `G3` + `G15` / `G11` Bench Build Pack

> **Status: `BENCH-BUILD-READY (PRE-G6)` — Do NOT cut full 6-DOF production metal yet.**
> This turnkey pack lets a solo garage-robotics founder close the highest-risk open gates (**`G3`**, **`G15`**, **`G11`**, and **`G8`** thermal baseline) on the bench *before* ordering full `G6` sheet metal. Every SKU traces verbatim to [`../BOM.md`](../BOM.md), [`../DESIGN.md`](../DESIGN.md), and [`../analysis/supply-chain.md`](../analysis/supply-chain.md).

---

## 1. Safety-First Pre-Flight Rules

1. **Power limit during bring-up:** Current-limit your bench supply to **`1.0 A @ 24.0 V`** during first power-on. Never raise past **`1.4 rad/s`** equivalent until **`G15`** oscilloscope proof and **`G4`** in-stock E-stop relay pass.
2. **Hard `DO-NOT-BUY` check:** Confirm your bench kit contains **NO** `DRV8874` primary, **NO** `DRV8243SQDGQRQ1`, **NO** `SB115-105-G`, **NO** `AMT102-V` joint sensor, **NO** `LPS22HB`/`LPS25HB`, **NO** `SMCJ33A`, and **NO** spring-loaded belt idler. See [`sourcing_audit_draft.md`](sourcing_audit_draft.md) §4.
3. **Branch discipline:** Test **Branch A (`50.4:1` default)** ONLY.

---

## 2. Parallel Rig A — `G3` + `G15` Single-Axis Motor, Thermal & Regen Bench

### 2.1 Minimal Wiring Topology (Power & Safety Downstream Rule)

```text
[24 V Wall PSU / Bench Supply]
            │
            ▼
[G4 NC Latching E-Stop + Dual-Channel Force-Guided Relay]
   ├──► Cuts 24 V brake coil (fast-decay TVS/Zener flyback)
   └──► Asserts DRV8873 nSLEEP/DISABLE
            │
   (Downstream of relay — ALWAYS CONNECTED per P-2!)
            ├──► [>= 4,700 uF / >= 50 V low-ESR Bulk Bank + Pre-Charge]
            ├──► [28.0–28.5 V Active MOSFET Brake-Chopper] ──► [3.3 ohm HS25 25 W bolted to 6061-T6 plate]
            ├──► [SMCJ26A Fast-Transient TVS Backup (< 15 A)]
            └──► [DRV8873HPWPR H-Bridge] ──► [Branch A J2 Eval Motor + HTD-3M-324 + Locked Jackscrew Idler]
                        ▲
                        └── [LAUNCHXL-F280049C (Mouser) OR EK-TM4C123GXL (DigiKey)]
                                 + [Optional B6 18–20 V Tool-Battery UPS via <= 2.0 ms Ideal-Diode OR-ing]
```

### 2.2 Step-by-Step Bring-Up & Pass/Fail Acceptance Table

| Step | Test Procedure | Pass Threshold (Required to Close Gate) |
|---|---|---|
| **A1** | 4-wire Kelvin winding resistance `R_m` at room temp (`20–25 °C`) | Recorded on datasheet sheet; confirm **strontium-ferrite** magnet class with vendor (`G3`) |
| **A2** | Spin shaft to log back-EMF constant `Ke` & no-load current `I₀` at `24.0 V` | `Kt ≥ 0.058 N·m/A` bare; matches `tx101_kinematics.py` Branch A constants (`G3`) |
| **A3** | Locked-rotor torque sweep at `1.0 / 2.0 / 3.0 A` (`≤ 5 s` bursts only!) | `≥ 0.12 N·m` cont. @ `≤ 2.0 A`; hardware `2–5 s` stall-timeout cuts drive (`G3`, Sprint 2 finding) |
| **A4** | `45 °C` continuous coupled thermal soak (thermocouple on motor housing + driver) | Motor winding **`< 105 °C`** (**`G3`**, else trigger `D6` gravity-comp revisit); `DRV8873HPWPR` PCB **`RθJA ≤ 34.5 °C/W`** or clamp **`≤ 2.95 A`** @ `55 °C` (**`G8`**) |
| **A5** | **Oscilloscope `G15` regen proof:** Full-speed emergency decel + E-stop relay drop | Peak **`V_bus < 33.0 V`**, chopper turns on at `28.0–28.5 V`, `0.4–0.9 V` separation below `SMCJ26A` clamp (`G15`) |
| **A6** | **Optional `B6` hot-swap proof:** Switch `24 V` wall → `18–20 V` tool-battery UPS at `35 W` | OR-ing gap **`≤ 2.0 ms`**, bus droop **`< 5.0%`** (`sim-validated`: `2.62%` @ `2.0 ms`, `G15`) |
| **A7** | **Belt tensioning & `24–48 h` run-in:** Open [`../tools/belt-tuner/index.html`](../tools/belt-tuner/index.html) | Export CSV pluck log at `t = 0 h`, `24 h`, and `48 h`; verify zero tooth skip (`G12`) |

---

## 3. Parallel Rig B — `G11` Tactile Silicone Waffle Jaw & Piezo/Baro Bench

> **IP / FTO PATENT WATCH (`G0-IP`):** Vacuum-potted MEMS barometric tactile pads (`LPS28DFW` encapsulated inside cured `Dragon Skin 10 NV`) overlap known academic/commercial patent clusters — including **`US9625333B2`** (Harvard; verify live maintenance-fee status on USPTO Patent Center), **`US10488284B2`** (Harvard; manufacturing method), and **`US11137311B2`** (Georgia Tech). Keep potted barometer testing strictly **`EXPERIMENTAL_RESEARCH_ONLY_PENDING_FTO_COUNSEL`**. For commercial kits or derivative hardware, evaluate the **FTO-clean `G11-FTO` alternative** (public-domain 1938 foil strain-gauge flexure **or** polymer thick-film FSR + **passive unpotted** Dragon Skin waffle grip pad + piezo contact trigger). See [`ip_legal_and_fto_screening.md`](ip_legal_and_fto_screening.md).

### 3.1 Casting the `Dragon Skin 10 NV` 4-Corner Waffle Pads
1. Print `g11_waffle_pad_mold_fdm` (`cad/tx101_rc2_g6_proto.py`, `68 × 38 × 10 mm`, leak-proof `≥ 2.43 mm` min wall, `±30 mm` M3 alignment pins) in PLA with `0.2 mm` layers, `0` supports.
2. Mount `5× LPS28DFW` barometric MEMS sensors per finger (`SA0` `0x5C`/`0x5D` via `TCA9548A`, DigiKey `$15.01`) and `1× LDT0-028K` piezo film (`Newark #27AC7261`, `$6.78 ea`) buffered locally **distal to `J5`**.
3. Degas Smooth-On **`Dragon Skin 10 NV`** (`$40.12` `2 lb` trial unit) under vacuum, pour into mold over the sensor cavity, clamp lid with `2× M3` pins, and cure per Smooth-On datasheet.

### 3.2 Pass/Fail Tactile Calibration Table (`G11`)

| Step | Test Procedure | Pass Threshold |
|---|---|---|
| **B1** | Open-air auto-tare noise floor (`LPS28DFW` Mode 2, `200 Hz` ODR) | RMS noise consistent with `0.57 Pa` class; confirm `3,046.75 hPa` headroom (`G11`) |
| **B2** | Dead-weight calibration (`50 g → 1,000 g`) across pad face | Record empirical elastomer transfer `α`, contact stiffness `k`, and friction `μ` (replaces sim screening defaults) |
| **B3** | `1 ms` `LDT0-028K` piezo contact ISR timing test (scope) | Triggers `SoftCloseStateMachine` stop in **`≤ 1–2 ms`** before barometric `20 ms` lag overshoots |
| **B4** | Empty soft koozie vs filled rigid can discrimination (`25` trials each) | Matches Sprint 4 `12.0 mm` deflection threshold (`sim-validated`: `94%` acc, `100%` soft crush avoidance) |
| **B5** | **Fragile-object proof:** Unassisted raw-egg grasp endurance | **`≥ 60` consecutive zero-fracture grasps** (`≲ 5%` upper fracture bound @ 95% confidence, **`G11`**) |

---

## 4. Software Smoke Checks (Before Any Motion)

```sh
# 1. Verify all 36 kinematics, safety ODE, LeRobot v3, endurance, chaos & collision tests
pytest -v software/

# 2. Explore RC2 (+95 deg) vs G6 (+120 deg), G12 keep-out, E2 clamp & DRV8873 Tj offline
# Open tools/reach-inspector/index.html in any local browser (zero internet required)

# 3. Measure HTD-3M-324 acoustic pluck frequency & export CSV run-in log
# Open tools/belt-tuner/index.html in any local browser (zero internet required)

# 4. Fit G11 / G11-FTO dead-weight tactile curve, stiffness k, friction mu & export JSON
# Open tools/tactile-cal/index.html in any local browser (zero internet required)
```

---

## 5. Gate Sign-Off Rule Before Cutting Full `G6` Metal

Freeze vendor motor/brake datums and send the `3` flat `6061-T6` DXFs (`base_turret_plate`, `turret_side_plate`, optional `b6_base_plate`) + `5052-H32` bend files **only after** Steps **A1–A5** (`G3`/`G8`/`G15`) and **B1–B5** (`G11`) record **PASS** with raw photos, CSVs, and scope traces archived in git.
