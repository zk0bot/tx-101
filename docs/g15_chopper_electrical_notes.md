# TX-101 Gate `G15` — Active Brake-Chopper Electrical Design & Hysteresis Specification

> **Status: `SIM_SCREENING_ONLY` — `OPEN GATE G15 (Safety Critical)`.**
> This document defines the electrical sizing, tolerance budget, E-stop wiring rule (`P-2`), and bench oscilloscope acceptance criteria for TX-101's `24 V` regenerative bus protection stage. It is **not** a build release, **not** real-validated, and **not** UL/CE/FCC/ISO 13849 certified. Experimental open-source hardware — builders assume all electrical and mechanical safety responsibility.
>
> **IP / FTO (`G0-IP`):** Built on textbook 1970s public-domain hysteretic shunt-regulator / brake-chopper prior art (reference + resistor divider + comparator + N-MOSFET + dump resistor). Zero proprietary IP identified; see [`ip_legal_and_fto_screening.md`](ip_legal_and_fto_screening.md).
>
> **No invented SKUs or prices:** Only verbatim `DESIGN.md` / `BOM.md` part classes (`DRV8873HPWPRQ1`, `HS25` `3.3 Ω`, `SMCJ26A`) and generic semiconductor classes (e.g., `2.500 V` shunt reference, open-collector/push-pull comparator, `V_DS >= 60 V` N-MOSFET) are named. Exact orderable part numbers and quotes freeze when **`G4`**, **`G8`**, and **`G15`** close.

---

## 1. Downstream E-Stop & Protected `24 V` Bus Topology (`E5` + `P-1` / `P-2`)

The single most common regenerative-bus failure is placing the E-stop relay *between* the motor drivers and the bulk capacitor / chopper. Dropping the relay mid-deceleration orphans the drivers' inductive back-EMF and drives `V_bus` above the `DRV8873HPWPRQ1` `40 V` absolute maximum.

**Mandatory `P-2` rule:** The `≥ 4,700 µF` bulk capacitor bank, `28.0–28.5 V` active brake-chopper shunt (`3.3 Ω` `HS25`), and `SMCJ26A` TVS **MUST remain permanently wired downstream (motor-driver side)** of the force-guided E-stop power-cut relay.

```text
  24 V ± 5% DC Wall PSU (<= 25.2 V max)
  [or optional 18-20 V XT60 UPS Dock -> boost + ideal-diode OR-ing]
          |
     [Main Fuse]
          |
     [Pre-Charge / Inrush Limiter]
          |
     === K1 Force-Guided Dual-Channel Safety Relay (G4, NC latching E-stop) ===
     |                              |                          |
     | Pole 1 (24 V Main Bus)       | Pole 2 (24 V Brake Rail) | Aux Contact
     v                              v                          v
  +--+------------------------------+                          |
  |  | (ALWAYS DOWNSTREAM OF K1)    |                          |
  |  +--[ >= 4,700 uF Bulk Bank ]   +--[ 24 V Spring Brakes ]  +--> DRV8873HPWPR
  |  |                              |        |                      nSLEEP / DISABLE
  |  +--[ Active Chopper Shunt ]    +--[ Fast-Decay Zener/TVS ]
  |  |     Fuse/Thermal Cutout +         Flyback Clamp
  |  |     HS25 3.3 ohm (mounted         (NEVER bare diode!)
  |  |     to 6061 base plate)
  |  |     + Low-side N-MOSFET (>=60 V)
  |  +--[ SMCJ26A TVS Backup ]
  |  |     (VBR_min=28.9 V, <15 A fast transients only)
  |  v
  6x DRV8873HPWPRQ1 H-Bridge Drivers (37/38 V op max, 40 V abs max)
  ----------------------------------------------------------------- GND (Star)
```

### Mandatory `G4` / `P-2` Safety Wiring Checks
- **Never orphan drivers:** `C_bus`, the `HS25` chopper, and `SMCJ26A` connect directly across the `DRV8873HPWPR` `VM`–`GND` rails with short, heavy copper/wire loops.
- **Fast-decay brake release:** Interrupt the `24 V` spring-brake coil with a dedicated force-guided pole (`Pole 2`) and clamp inductive kickback with a **Zener/TVS fast-decay network** (never a bare freewheeling diode, which stretches brake engagement time during gravity drops).
- **Driver disable:** Aux contact asserts `DRV8873HPWPRQ1` `nSLEEP`/`DISABLE` so drivers do not fight the mechanical brake.
- **Dump-resistor thermal sink:** Bolt the `HS25` `3.3 Ω` `25 W` chassis-mount resistor directly to the flat `0.187"` `6061-T6` base plate (`base_turret_plate_6061` / `g3_bench_base_plate_6061` mounting holes) with a thin film of thermal compound.

---

## 2. Hysteretic Comparator Sizing & Tolerance Budget

Using a textbook non-inverting comparator with positive-feedback hysteresis resistor `R_hyst` tied from `V_out` (`0 V` when OFF, `V_pull = 5.0 V` when ON) to the divider sense node `N`:

- Sense node `N` → comparator **`+` (non-inverting)** input
- Shunt reference `V_ref = 2.500 V` (`TL431B` / `LM4040` class) → comparator **`-` (inverting)** input
- `V_out` drives the low-side N-MOSFET gate (`0 V` = OFF, `+5.0 V` = ON)

### Exact KCL Equations
When `V_out = 0 V` (rising `V_bus`, chopper turns **ON**):

$$
V_{\text{on}} = V_{\text{ref}} \left(1 + \frac{R_{\text{top}}}{R_{\text{bot}}} + \frac{R_{\text{top}}}{R_{\text{hyst}}}\right)
$$

When `V_out = V_pull` (falling `V_bus`, chopper turns **OFF**):

$$
V_{\text{off}} = V_{\text{on}} - V_{\text{pull}} \frac{R_{\text{top}}}{R_{\text{hyst}}}, \qquad
\Delta V_{\text{hyst}} = V_{\text{on}} - V_{\text{off}} = V_{\text{pull}} \frac{R_{\text{top}}}{R_{\text{hyst}}}
$$

### Standard `E96` Reference Example (`V_ref = 2.500 V`, `V_pull = 5.0 V`)
- **`R_top = 102 kΩ`**, **`R_bot = 10.0 kΩ`**, **`R_hyst = 1.02 MΩ`**
  - Nominal **`V_on = 28.250 V`**, **`V_off = 27.750 V`**, **`ΔV_hyst = 0.500 V`**.
  - Divider quiescent draw at `24.0 V`: `~0.21 mA` (`~5 mW`).
  - **Open-collector comparator note:** If using an open-collector comparator (`LM393`/`LM311` class) with pull-up `R_pu` to `+5 V`, `R_pu` sits in series with `R_hyst` during turn-ON. Keep `R_pu << R_hyst` (e.g., `4.7 kΩ` vs. `1.02 MΩ` → `< 0.5%` hysteresis shift) or use a push-pull comparator / dedicated gate driver.

### Worst-Case Tolerance Budget (`28.0–28.5 V` Target Window vs. `SMCJ26A` `VBR_min = 28.9 V`)

| Component Grade | Formula Case | `V_on,min` | `V_on,max` | Spread | Margin Below `28.9 V` TVS Knee | Status |
|---|---|---:|---:|---:|---:|---|
| **`±1.0%` ref + `±1.0%` R** | Ideal `28.20 V` (`k = 11.28`, no hyst) | `27.414 V` | **`29.006 V`** | `±0.796 V` | **`-0.106 V`** | **FAIL (TVS conducts first)** |
| **`±1.0%` ref + `±1.0%` R** | `E96` w/ `R_hyst` (`28.25 V` nom) | `27.463 V` | **`29.058 V`** | `±0.798 V` | **`-0.158 V`** | **FAIL (TVS conducts first)** |
| **`±0.5%` ref + `±1.0%` R** | Ideal `28.20 V` (no hyst) | `27.553 V` | `28.863 V` | `±0.655 V` | `+0.037 V` | **MARGINAL (no tempco headroom)** |
| **`±0.5%` ref + `±0.1%` R** | Ideal `28.20 V` (no hyst) | `28.008 V` | `28.393 V` | `±0.192 V` | **`+0.507 V`** | **PASS** |
| **`±0.5%` ref + `±0.1%` R** *(plus `±2%` `V_pull` on `V_off` only)* | `E96` `102k/10k/1.02M` (`28.25 V` nom) | **`28.058 V`** | **`28.443 V`** | `±0.193 V` | **`+0.457 V`** | **PASS (recommended default)** |
| **`±0.25%` ref + `±0.1%` R** | `E96` `102k/10k/1.02M` (`28.25 V` nom) | `28.128 V` | `28.372 V` | `±0.122 V` | **`+0.528 V`** | **PASS (high-margin option)** |

**Design recommendation:** Do **not** use `±1%` divider resistors with a `±1%` reference — worst-case drift collides with `SMCJ26A` `VBR_min = 28.9 V` and dumps sustained energy into the TVS instead of the `HS25` resistor. Specify a **`±0.5%` `2.500 V` reference + `±0.1%` thin-film divider resistors** (or bench-trim a multi-turn pot inside `28.0–28.4 V` and seal with threadlock/paint) so `V_off` stays `≥ 2.34 V` above the `25.2 V` (`24 V + 5%`) regulated PSU ceiling and `V_on` stays `≥ 0.45 V` below the `28.9 V` TVS knee.

*(Note: verify `V_on` across `0–55 °C` ambient during `G15` using low-tempco `≤ 25 ppm/°C` thin-film resistors so thermal drift remains `< 0.05 V`.)*

---

## 3. Low-Side MOSFET & Gate-Drive Requirements (Generic Class)

- **Drain-source rating:** `V_DS >= 60 V` (`≥ 1.8×` the `33 V` `G15` ceiling; protects against `40 V` transient spikes).
- **Logic-level gate:** Fully enhanced at `V_GS = 4.5–5.0 V` (or drive `V_GS = 10–12 V` via a dedicated low-side gate driver if selecting a standard-threshold FET).
- **On-resistance:** `R_DS(on) <= 25 mΩ` at drive `V_GS` so conduction loss at `9.5 A` peak (`5.0 J` fault) is `< 2.3 W` pulsed (`< 1%` of `297.5 W` dump power).
- **Safe gate network:**
  - `10 kΩ–100 kΩ` **gate-to-source pull-down** (keeps MOSFET safely OFF during MCU/comparator brownout or power-up).
  - `10–22 Ω` series **gate damping resistor** (prevents parasitic ringing on fast turn-on).
  - Optional `12–15 V` **gate-to-source Zener clamp** if powered from a higher auxiliary rail.
- **Single-pulse SOA check:** At `28.2–31.3 V`, `8.55–9.49 A` for `~6–15 ms` (unclamped `R_dump = 3.3 Ω` limits current automatically). Confirm the chosen FET's datasheet `10 ms` single-pulse SOA curve comfortably encloses `(33 V, 10 A)` at `T_case = 55 °C`.

---

## 4. Real ODE Regen Sweep & `HS25` Dump-Resistor Budget (`software/tx101_safety_sim.py`)

Values computed directly by `simulate_regen_bus()` (`C_bus = 4,700 µF`, `R_dump = 3.3 Ω`, `pulse_ms = 15.0 ms` half-sine, `SMCJ26A` `VBR_min = 28.9 V`, `VC = 42.1 V @ 35.7 A`, `dt = 10 µs`).

### Nominal Energy Sweep (`V_on = 28.2 V`, `V_off = 27.7 V`)

| `E_regen` (`J`) | Mode | `V_peak` (`V`) | `I_TVS,pk` (`A`) | `E_TVS` (`J`) | `I_chop,pk` (`A`) | `P_chop,pk` (`W`) | `E_chop` (`J`) | `P_avg` (`1/5 s`) | `P_avg` (`1/min`) | `< 33 V` (`G15`) |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `1.45` | Passive (no chop) | `30.41` | `4.076` | `0.8410` | — | — | — | — | — | `true` |
| **`1.45`** | **Active chopper** | **`28.21`** | **`0.000`** | **`0.0000`** | `8.55` | `241.1` | `0.990` | `0.198 W` | `0.0165 W` | **`true`** |
| `3.00` | Passive (no chop) | `32.22` | `8.969` | `2.3911` | — | — | — | — | — | `true` |
| **`3.00`** | **Active chopper** | **`29.36`** | `1.244` | `0.1187` | `8.90` | `261.2` | `2.427` | `0.485 W` | `0.0405 W` | **`true`** |
| **`5.00`** | **Active chopper** | **`31.33`** | `6.575` | `1.3250` | `9.49` | `297.5` | `3.224` | `0.645 W` | `0.0537 W` | **`true`** |

### Chopper Window Corner Sweep (`ΔV_hyst = 0.50 V`, `R_dump = 3.3 Ω`)

| `V_on` (`V`) | `V_off` (`V`) | `E_regen` (`J`) | `V_peak` (`V`) | `I_TVS,pk` (`A`) | `I_chop,pk` (`A`) | `P_chop,pk` (`W`) | `E_chop` (`J`) | `P_avg` (`1/5 s`) | `< 33 V` |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `28.0` | `27.5` | `1.45` | `28.00` | `0.000` | `8.49` | `237.6` | `1.006` | `0.201 W` | `true` |
| `28.0` | `27.5` | `3.00` | `29.33` | `1.171` | `8.89` | `260.7` | `2.408` | `0.482 W` | `true` |
| `28.2` | `27.7` | `1.45` | `28.21` | `0.000` | `8.55` | `241.1` | `0.990` | `0.198 W` | `true` |
| `28.2` | `27.7` | `3.00` | `29.36` | `1.244` | `8.90` | `261.2` | `2.427` | `0.485 W` | `true` |
| `28.5` | `28.0` | `1.45` | `28.51` | `0.000` | `8.64` | `246.2` | `0.958` | `0.192 W` | `true` |
| `28.5` | `28.0` | `3.00` | `29.40` | `1.345` | `8.91` | `261.9` | `2.345` | `0.469 W` | `true` |

**`HS25` `3.3 Ω` pulse-rating caution:** Steady-state average dissipation is tiny (`0.017–0.645 W << 25 W`), **but** peak instantaneous power reaches **`241.1–297.5 W`** (`9.6×–11.9×` rated continuous `25 W` for `~6–15 ms`). Before closing `G15`, confirm the procured wirewound `HS25` resistor's **short-time overload / pulse-energy datasheet curve** handles `≥ 3.5 J` single-pulse and `~10×` rated power for `15 ms` (and double-check `10×` fault/stuck-ON protection: a `3.3 Ω` stuck-ON chopper continuously draws `7.27 A` / `174.5 W` from a `24 V` PSU — `7.64 A` / `192.4 W` @ `25.2 V` — so a `10 A` slow-blow fuse WILL NOT blow! Use a **`90–125 °C` thermal cutout bonded directly to the `HS25` chassis** plus confirmed PSU current-foldback, or a `2–3.15 A` time-lag fuse verified `I²t >= 2× 0.68 A²s`).

---

## 5. Ideal-Diode Battery Hot-Swap Droop (`simulate_hotswap_droop`, `C_bus = 4,700 µF`, `23.0 W`)

| Switchover Gap `t_gap` (`ms`) | End Bus Voltage (`V`) | Droop (`%`) | `< 5.0%` (`G15`) |
|---:|---:|---:|---|
| `0.5` | `23.898` | `0.43%` | `true` |
| `1.0` | `23.795` | `0.85%` | `true` |
| `2.0` | `23.589` | `1.71%` | `true` |
| `3.0` | `23.380` | `2.58%` | `true` |

---

## 6. Gate `G15` 4-Shot Oscilloscope Bench Acceptance Matrix

Run on the single-axis `G3`+`G15` bench rig (see [`bench_build_pack_g3_g15_g11.md`](bench_build_pack_g3_g15_g11.md)) with current-limited PSU and safety glasses:

| Shot | Test Setup | Probe Channels | Pass Criterion (`REAL_VALIDATED` Required) |
|---|---|---|---|
| **1 — Knee & Hysteresis** | Slow programmable ramp `24.0 → 30.0 → 24.0 V` (current-limited, no motors) | CH1: `V_bus`, CH2: MOSFET `V_GS`, CH3: `I_HS25` | Turn-ON strictly inside **`28.0–28.5 V`**, turn-OFF **`> 25.2 V`**, `0` oscillation/chatter at threshold, `ΔV_hyst ≈ 0.4–0.6 V` |
| **2 — Emergency Decel Regen** | Full-speed Inertia Arm decel stop (`1.45 J` and worst-case `3.0 J` simulated drop) | CH1: `V_bus`, CH2: `I_HS25`, CH3: `I_TVS` (or differential shunt) | **`V_bus < 33.0 V`**, **`0.4–0.9 V`** chopper-to-TVS separation verified, `I_TVS < 15 A` |
| **3 — E-Stop Drop Downstream Check** | Trigger NC latching E-stop mid-deceleration | CH1: `V_bus`, CH2: Brake coil `V_coil`, CH3: `nSLEEP` | Drivers never orphaned (`V_bus < 33.0 V`); fast-decay Zener/TVS clamps coil cleanly (release time logged vs. spec) |
| **4 — Hot-Swap Ride-Through** | Pull wall DC / trigger ideal-diode OR-ing switchover under `≥ 23 W` load | CH1: `V_bus` (AC-coupled + DC), CH2: `V_batt` | **`Droop < 5.0%`** (`V_bus > 22.8 V`), zero MCU/encoder brownout reset |

---

## 7. Related Repo References
- [`../DESIGN.md`](../DESIGN.md) §§4, 7, 9 (`E5`, `P-1`, `P-2`, `B6`, `G4`, `G8`, `G15`)
- [`../BOM.md`](../BOM.md) (`HS25`, `SMCJ26A`, `DRV8873HPWPRQ1`, `DO-NOT-BUY` list)
- [`../software/tx101_safety_sim.py`](../software/tx101_safety_sim.py) & [`../software/test_tx101_safety_sim.py`](../software/test_tx101_safety_sim.py)
- [`bench_build_pack_g3_g15_g11.md`](bench_build_pack_g3_g15_g11.md)
- [`ip_legal_and_fto_screening.md`](ip_legal_and_fto_screening.md)
