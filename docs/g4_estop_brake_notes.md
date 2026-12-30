# TX-101 Gate `G4` / `B3` — E-Stop & `24 V` Spring-Brake Fast-Decay Flyback Notes

> **Status: `SIM_SCREENING_ONLY` — `OPEN GATES G2 & G4 (Safety Critical)`.**
> This document defines the dual-channel force-guided E-stop wiring rules (`P-2`), spring-applied holding-brake fast-decay flyback sizing, analytical `RL` coil-decay curves, and bench acceptance tests for TX-101. It is **not** a build release, **not** real-validated, and **not** ISO 13849 / IEC 60204-1 / UL / CE certified. Experimental open-source hardware — builders assume all electrical and mechanical safety responsibility.
>
> **IP / FTO (`G0-IP`):** Built on textbook 1960s public-domain electromechanical relay, spring-applied friction brake, and Zener/TVS inductive flyback clamp prior art. Zero proprietary IP identified; see [`ip_legal_and_fto_screening.md`](ip_legal_and_fto_screening.md).
>
> **No invented SKUs or prices:** Only verbatim `DESIGN.md` / `BOM.md` references (`DRV8873HPWPR`, `SMCJ26A`, `HS25` `3.3 Ω`, excluded backordered `SB115-105-G`, and generic Warner Electric FSB/XS spring-applied brake class) appear here. Final in-stock E-stop/relay SKUs and brake coil `R`/`L`/`P` specs freeze when **`G4`** and **`G2`** close.

---

## 1. Downstream E-Stop & Dual-Pole `P-2` Interlock Topology

TX-101's E-stop must **simultaneously**:
1. Cut incoming `24 V` power to the motor-driver bus **while leaving `C_bus`, the `HS25` brake chopper, and `SMCJ26A` TVS permanently wired downstream (`P-2`)** — see [`g15_chopper_electrical_notes.md`](g15_chopper_electrical_notes.md) §1.
2. Break power to the **`J2`/`J3` `24 V` spring-applied friction brake coils** (`B1`/`B2`, strictly **non-permanent-magnet**, `0 W` holding power) via a **dedicated force-guided relay pole** so a single welded motor-bus contact cannot hold a brake open.
3. Assert **`DRV8873HPWPR` `nSLEEP` / `DISABLE`** via an auxiliary contact so the H-bridges go high-Z and do not fight the mechanical brake engagement.

```text
  NC Latching E-Stop Mushroom Button (Dual-Channel, G4 in-stock SKU)
        |                                       |
     Ch. A                                   Ch. B
        v                                       v
  [ K1 Dual-Channel Force-Guided 24 V Safety Relay (G4; SB115-105-G EXCLUDED) ]
    |                       |                           |
    | Pole 1 (NO, 24 V Bus) | Pole 2 (NO, Brake Rail)   | Aux Contact (NO/NC)
    v                       v                           v
  To Downstream P-2 Bus    24 V Brake Coil Common      MCU E-Stop Input
  (>=4,700 uF + HS25        |         |                + Hardware DRV8873
   Chopper + SMCJ26A        |         |                  nSLEEP / DISABLE
   + 6x DRV8873HPWPR)    [J2 Coil] [J3 Coil]
                            |         |
                            +----+----+---[ Fast-Decay Clamp: Series Diode + Zener/TVS ]
                                 |        (placed right at coil/harness; NEVER bare diode!)
                                 v
                           Brake Return (GND)
```

### Mandatory `G4` / `B3` Wiring Rules
- **No bare freewheeling diode across brake coils:** A `0.7 V` diode recirculates coil energy slowly and drags drop-out release `5.25×`–`7.08×` longer than a `24–36 V` Zener/TVS clamp (quantified in §2).
- **Single-point clamp placement:** Mount each coil's fast-decay network (blocking diode + unidirectional/bidirectional Zener/TVS, or bidirectional TVS directly across the coil if polarity-agnostic) **at the brake coil connector or immediately downstream of Pole 2**. Never route an unclamped `24 V` inductive flyback node alongside shielded `5 V` `AMT21` / `LDT0-028K` signal harnesses.
- **Independent brake switching:** Never power `J2`/`J3` brake coils off the bulk-capacitor-backed `24 V` motor bus. If the brake coils sit downstream of `C_bus` (`≥ 4,700 µF`), capacitor bleed keeps the brakes **released** after E-stop! Brakes must draw strictly from the **Pole-2-switched** unbuffered `24 V` rail (or an independent `B6` keep-alive path explicitly gated by K1 Pole 2).
- **Manual reset only:** K1 must not auto-re-energize when the E-stop mushroom is twisted out. Require a deliberate physical reset button check + `AMT21` witness-pin check (`tx101_homing_recovery.py`) if outage sag exceeds **`5.0°`**.
- **Excluded backordered part (`BOM.md`):** **`SB115-105-G`** is backordered through April 2027 and **excluded** from TX-101 builds; capture in-stock distributor evidence for a dual-channel `24 V` force-guided safety relay substitute (`$55–$90` budget band) to close **`G4`**.

---

## 2. Exact `RL` Coil Fast-Decay Analysis (Why Bare Diodes Fail Safety)

For an ideal inductive brake coil (`L`, `R`) energized at `V_bus = 24.0 V` (`I₀ = V_bus / R`, `E_coil = ½ L I₀²`) and opened into a constant reverse clamp voltage `V_clamp` (diode `0.7 V`, or Zener/TVS `V_Z + 0.7 V`):

$$
i(t) = \left(I_0 + \frac{V_{\text{clamp}}}{R}\right) e^{-(R/L)\,t} - \frac{V_{\text{clamp}}}{R}
$$

Exact time to decay from `I₀` to fraction `f · I₀` (and complete zero current `t₀` at `f = 0`):

$$
t(f) = \frac{L}{R} \ln\!\left(\frac{I_0 + V_{\text{clamp}}/R}{f\,I_0 + V_{\text{clamp}}/R}\right)
$$

Exact energy absorbed by the clamp network over `[0, t₀]`:

$$
E_{\text{clamp}} = V_{\text{clamp}}\left[\frac{L}{R} I_0 - \frac{V_{\text{clamp}}}{R}\,t_0\right], \qquad
E_{\text{winding}} = E_{\text{coil}} - E_{\text{clamp}}
$$

### Scale-Invariant Trade-Off (Independent of Coil `R` and `L`)

At `V_bus = 24.0 V`, the decay speedup vs. a bare `0.7 V` diode and the fraction of stored magnetic energy absorbed by the clamp depend **only** on `V_clamp / V_bus`:

| Clamp Network (across coil) | Effective `V_clamp` | Peak Open-Node `V_sw = V_bus + V_clamp` | `t₀` Speedup vs. Bare Diode | Energy Absorbed in Clamp (`E_clamp / E_coil`) | Recommended Role |
|---|---:|---:|---:|---:|---|
| Bare freewheel diode | `0.7 V` | `24.7 V` | **`1.00×`** | `5.2%` | **DO NOT USE** (sluggish gravity drop) |
| **`24 V` Zener/TVS + diode** | **`24.7 V`** | **`48.7 V`** | **`5.25×`** | **`62.0%`** | **Recommended baseline** (`48.7 V` contact stress) |
| **`33 V` Zener/TVS + diode** | **`33.7 V`** | **`57.7 V`** | **`6.63×`** | **`68.8%`** | **Fast-drop option** (diminishing returns past `33 V`) |
| `36 V` Zener/TVS + diode | `36.7 V` | `60.7 V` | `7.08×` | `70.5%` | Marginal (`+0.9 ms` gain vs. `+12 V` stress over `24 V`) |

### Parametric `24 V` Coil Decay Table (`4–8 W`, `0.25–1.00 H` Screening Band)

> Exact `R`, `L`, and dropout current (`typically 10%–20% of I₀`) depend on the frozen **`G2`** brake datasheet.

| Coil Class | `R` / `I₀` / `E_coil` | Clamp | `t₂₀%` | `t₁₀%` | `t₀` (Zero `I`) | `E_clamp` | Free-Fall `½gt₀²` | Coast @ `0.5 m/s` |
|---|---|---|---:|---:|---:|---:|---:|---:|
| `4 W, 0.50 H` | `144.0 Ω` / `0.167 A` / `6.9 mJ` | Bare diode `0.7 V` | `5.22 ms` | `7.21 ms` | `12.37 ms` | `0.4 mJ` | `0.75 mm` | `6.19 mm` |
| `4 W, 0.50 H` | `144.0 Ω` / `0.167 A` / `6.9 mJ` | `24 V` TVS+D `24.7 V` | `1.74 ms` | `2.04 ms` | **`2.36 ms`** | `4.3 mJ` | `0.03 mm` | `1.18 mm` |
| `6 W, 0.50 H` | `96.0 Ω` / `0.250 A` / `15.6 mJ` | Bare diode `0.7 V` | `7.82 ms` | `10.81 ms` | **`18.56 ms`** | `0.8 mJ` | `1.69 mm` | **`9.28 mm`** |
| `6 W, 0.50 H` | `96.0 Ω` / `0.250 A` / `15.6 mJ` | `24 V` TVS+D `24.7 V` | `2.61 ms` | `3.05 ms` | **`3.54 ms`** | `9.7 mJ` | `0.06 mm` | **`1.77 mm`** |
| `6 W, 0.50 H` | `96.0 Ω` / `0.250 A` / `15.6 mJ` | `33 V` TVS+D `33.7 V` | `2.11 ms` | `2.44 ms` | **`2.80 ms`** | `10.7 mJ` | `0.04 mm` | **`1.40 mm`** |
| `8 W, 1.00 H` | `72.0 Ω` / `0.333 A` / `55.6 mJ` | Bare diode `0.7 V` | `20.86 ms` | `28.83 ms` | **`49.49 ms`** | `2.9 mJ` | **`12.01 mm`** | **`24.75 mm`** |
| `8 W, 1.00 H` | `72.0 Ω` / `0.333 A` / `55.6 mJ` | `24 V` TVS+D `24.7 V` | `6.96 ms` | `8.14 ms` | **`9.43 ms`** | `34.5 mJ` | `0.44 mm` | **`4.71 mm`** |
| `8 W, 1.00 H` | `72.0 Ω` / `0.333 A` / `55.6 mJ` | `33 V` TVS+D `33.7 V` | `5.62 ms` | `6.51 ms` | **`7.47 ms`** | `38.2 mJ` | `0.27 mm` | **`3.73 mm`** |

**Key design takeaway:** Even a **`24 V` Zener/TVS + diode** (`V_sw = 48.7 V`) captures **`~80%` of the maximum practical speedup**, keeping coil electrical decay under **`10 ms`** across the entire `4–8 W`, `0.25–1.00 H` band with only **`9.7–34.5 mJ`** per E-stop pulse (well inside standard `600 W` / `1,500 W` TVS single-pulse ratings and well within `100 V` `V_DS` margin if ever low-side switched for automated brake testing).

> **Note on total mechanical engagement time:** Coil electrical decay `t(f)` adds to (a) K1 relay contact dropout time and (b) mechanical armature air-gap travel. Measure **total E-stop-to-zero-velocity time and peak angular sag (`≤ 5.0°` `G2`/`G10` target)** on the physical bench rig.

---

## 3. Interaction with `G10` Homing Recovery & `G2` Hold Torque

- **Opposing hold torque (`DESIGN.md` §7):** Non-PM spring-applied brakes on `J2`/`J3` provide `0 W` passive hold (`5.90 N·m` conservative / `9.69 N·m` backdrive coupled opposing hold; `M3` brake limiting).
- **Power-loss / E-stop sag limit (`G10`):** [`../software/tx101_homing_recovery.py`](../software/tx101_homing_recovery.py) allows zero-drift automatic restart via `AMT21` absolute encoders if outage sag stays **`≤ 5.0°`** (and belt slip **`≤ 2.5°`**). Any E-stop drop exhibiting **`> 5.0°`** joint sag latches `fault_requires_witness_home` until the operator inserts the `3.2 mm` M3 witness pin at `q = 0` and calls `confirm_witness_zero()`.
- **Continuous brake-coil thermal check (`B1`/`B2`):** When energized continuously during normal operation (`4–8 W` × `2` coils = **`8–16 W`** steady draw), verify coil surface temperature stays below insulation class rating at **`45 °C` / `55 °C`** ambient — or confirm datasheet PWM/economizer hold rating if supported by the chosen **`G2`** brake SKU.

---

## 4. `G4` + `G2` Physical Bench Verification Checklist

1. **In-stock distributor capture (`G4`):** Record live stock screenshots/PDFs (kept out of git) for dual-channel NC latching E-stop + `24 V` force-guided safety relay (`$55–$90` budget; **`SB115-105-G` excluded**).
2. **Non-PM proof (`G2`):** Verify vendor datasheet explicitly states **spring-applied, power-off friction brake** (zero permanent-magnet fail-unsafe hold).
3. **Coiled-decay scope shot:** Trigger E-stop while measuring `V_coil`, `I_coil` (shunt/current probe), and `V_bus` downstream of `K1`:
   - Confirm `V_clamp` cleanly clamps near `24.7–33.7 V` (no bare diode tail, no ringing spikes exceeding relay contact rating).
   - Confirm `V_bus < 33.0 V` throughout emergency deceleration (**`G15`**).
   - Confirm `J2`/`J3` coils are **not** back-fed by `C_bus`.
4. **Drop-sag witness test (`G2`/`G10`):** Drop E-stop at worst-case horizontal extension with **`0.5 kg`** payload; measure total stop time and joint sag (`≤ 5.0°` target for automatic `AMT21` recovery).
5. **Single-fault contact test:** Verify K1 auxiliary contact drops `DRV8873HPWPR` `nSLEEP`/`DISABLE` cleanly and requires **manual reset** before motion re-enables.

---

## 5. Related References
- [`g15_chopper_electrical_notes.md`](g15_chopper_electrical_notes.md) — Downstream `P-2` bus protection, `E96` divider tolerance budget & `SMCJ26A` margin.
- [`sourcing_audit_draft.md`](sourcing_audit_draft.md) — `G2`/`G4` procurement gates & verbatim `DO-NOT-BUY` exclusions.
- [`ip_legal_and_fto_screening.md`](ip_legal_and_fto_screening.md) — `G0-IP` screening & experimental hardware disclaimer.
- [`../software/tx101_homing_recovery.py`](../software/tx101_homing_recovery.py) — `G10` `AMT21` outage-sag (`> 5.0°`) witness-pin lockout.
- [`../tools/chopper-calc/index.html`](../tools/chopper-calc/index.html) — Offline browser `G15` brake-chopper ODE & `E96` tolerance calculator.
