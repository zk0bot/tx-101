# TX-101 Gate `G11-FTO` — Strain-Gauge Bridge & `LDT0-028K` Piezo ISR Daughter-PCB Signal Chain Notes

> **Status: `SIM_SCREENING_ONLY` — `OPEN GATE G11 / G11-FTO`.**
> Analytical signal-chain sizing, distal-to-`J5` daughter-PCB partitioning (`P-4`), noise/thermal budgets, and bench acceptance criteria for TX-101's tactile gripper electronics. **Not** a build release, **not** real-validated, and **not** UL/CE/FCC/ISO certified. Experimental open-source hardware — builders assume all electrical and mechanical safety responsibility.
>
> **IP / FTO (`G0-IP`):** Default **`G11-FTO`** path uses 1938 Simmons/Ruge public-domain bonded foil strain-gauge prior art on a binocular `6061-T6` flexure beam paired with a **passive, unpotted** `Dragon Skin 10 NV` 4-corner waffle grip pad (`0` embedded barometer, `0` vacuum pump) plus `LDT0-028K` transient contact film. Vacuum-potted MEMS barometer pads (`LPS28DFW` + cured elastomer) remain strictly **`EXPERIMENTAL_RESEARCH_ONLY_PENDING_FTO_COUNSEL`** — see [`ip_legal_and_fto_screening.md`](ip_legal_and_fto_screening.md).
>
> **No invented SKUs or prices:** Only verbatim `DESIGN.md` / `BOM.md` part names (`LDT0-028K`, `TCA9548A`, `Dragon Skin 10 NV`, `LPS28DFW`) and generic semiconductor classes (e.g., 24-bit Σ-Δ bridge ADC, instrumentation amplifier, CMOS/JFET op-amp, dual Schottky clamp) are referenced. Orderable BOM lines freeze at **`G6` / `G11`**.

---

## 1. Distal-to-`J5` Daughter-PCB Partitioning (`P-4` Compliance)

`J5` spans **`−157°..+163°` (`320.0°`)**. Routing raw high-impedance piezo leads (`480 pF` source) or unamplified microvolt strain-bridge signals across `J5` alongside `24 V` PWM motor wiring causes severe capacitive signal loss, triboelectric cable noise, and EMI false triggers.

**Mandatory `P-4` rule:** Mount all high-Z analog conditioning, bridge digitization, and (if populated for research) the `TCA9548A` I²C mux **locally on a wrist/gripper daughter PCB distal to `J5`**. Only low-impedance digital SPI/I²C and `3.3 V` / `5.0 V` comparator ISR logic lines cross the `320.0°` `J5` roll axis inside a **shielded high-flex silicone/PTFE cable** with strain-relieved loops (`G6`).

```text
  [LEFT & RIGHT G11-FTO GRIPPER FINGERS — DISTAL TO J5]
   |                                                |
   |  (A) Default G11-FTO Path                      |  (B) Transient Contact Trigger (Gp4 / P-4)
   |  4x Bonded Foil Gauges / finger                |  1x LDT0-028K Piezo Film / finger
   |  (1,000 ohm recommended, full bridge)          |  (480 pF typ, 370-620 pF range)
   v                                                v
  +-----------------------------------------------------------------------------+
  |  WRIST / GRIPPER DAUGHTER PCB (DISTAL TO J5 — ZERO HIGH-Z CROSSING)         |
  |                                                                             |
  |  [2x Bridge Front-End]                  [2x High-Z Piezo Buffer + ISR]      |
  |   Ratiometric 24-bit Sigma-Delta ADC     10-47k series R + dual Schottky    |
  |   (PGA G=128, Vexc=5.0 V, Option A)      + 10-22 MOhm bleed + guard ring    |
  |   [OR Ext INA G=200-250, Option B]       + CMOS/JFET op-amp (Ib ~ 10 pA)    |
  |                                          + Window/threshold comparator      |
  |                                                                             |
  |  [Optional Research-Only Header: EXPERIMENTAL_RESEARCH_ONLY_PENDING_FTO]    |
  |   TCA9548A I2C Mux (5x2 SA0 LPS28DFW) — unpopulated in default G11-FTO      |
  +-----------------------------------------------------------------------------+
                                  |
     Shielded high-flex silicone/PTFE cable (strain-relieved 320.0° J5 loop)
     ONLY: 3.3V/5V logic power, GND (single-point shield tie), SPI/I2C, 2x ISR_N
     Physically separated from 24 V switched motor PWM harness!
                                  v
  [MAIN CONTROLLER — <= 1 ms EXTI Hardware ISR -> SoftCloseStateMachine]
```

---

## 2. `G11-FTO` Full-Bridge Sensitivity, Gain & ADC Budget

All baseline force/strain numbers come directly from [`../cad/tx101_g11_fto_strain_finger.py`](../cad/tx101_g11_fto_strain_finger.py) (`6061-T6` `0.100"` / `2.54 mm` binocular flexure, `b = h = 2.54 mm`, `L_flex = 30.0 mm`, `Z = 2.731 mm³`, `GF = 2.0`, 4 active gauges in a full Wheatstone bridge, `V_excite = 5.0 V`):

| Load Case | Force (`N`) | Hinge Moment (`N·mm`) | Stress (`MPa`) | Strain (`µε`) | Bridge (`mV/V`) | Output @ `5.0 V` (`mV`) | SNR @ `1 µV_rms` | Tip `δ` (`mm`) | Yield FoS |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Contact threshold | `0.50` | `3.75` | `1.37` | `19.9` | `0.0399` | `0.199` | `46.0 dB` | `0.0024` | `201.0` |
| Rigid-gate check | `2.00` | `15.00` | `5.49` | `79.7` | `0.1594` | `0.797` | `58.0 dB` | `0.0094` | `50.3` |
| Design squeeze | `11.04` | `82.80` | `30.32` | `440.0` | `0.8800` | `4.400` | `72.9 dB` | `0.0520` | `9.1` |
| Max grasp | `15.00` | `112.50` | `41.19` | `597.8` | `1.1957` | `5.978` | `75.5 dB` | `0.0706` | `6.7` |

- **Linear sensitivity @ `5.0 V`:** **`0.3985 mV/N`** (**`19.93 µV` per `0.05 N` step**).
- **Zero-drift software tare:** Per-grasp open-air auto-tare runs identically to the baseline API (`SoftCloseStateMachine` consumes `force_n` in Newtons with zero schema changes).

### Front-End Architecture Comparison

| Option | Architecture (Generic Class) | Full-Scale / Output @ `15 N` | Resolution per `0.05 N` | Key Advantage / Trade-Off |
|---|---|---|---|---|
| **Option A (Recommended)** | **Ratiometric 24-bit Σ-Δ bridge ADC** (`PGA G = 128`, `V_ref = V_exc`) | `V_ref = 5.0 V`: `±39.06 mV` (`15.3%` FS)<br>`V_ref = 2.5 V`: `±19.53 mV` (`30.6%` FS) | `19.93 µV` input (~`20×` above `1 µV_rms` noise floor) | **Cancels excitation-rail drift automatically**; minimal PCB area; native SPI/digital crossing across `J5` |
| **Option B (Alternative)** | **External Instrumentation Amp** (`G = 200–250`, mid-rail `1.65 V` ref) → MCU `12-bit` `3.3 V` ADC | `G = 100`: `+0.598 V`<br>`G = 200`: `+1.196 V`<br>`G = 250`: `+1.494 V` | `G = 100`: `2.5 LSBs`<br>`G = 200`: `4.9 LSBs`<br>`G = 250`: `6.2 LSBs` (`0.806 mV`/LSB) | Faster update rate than low-SPS Σ-Δ ADCs, **but** requires clean low-noise `3.3 V` ref and careful differential routing; higher offset-drift sensitivity |

### Gauge Resistance & Self-Heating Budget (`2.54 × 2.54 mm` Aluminum Webs)

Because the `G11-FTO` flexure webs are compact, gauge self-heating causes slow zero-drift during continuous `72 h+` duty cycles:

| Gauge Resistance | Excitation (`V`) | Bridge Current (`mA`) | Total Power (`mW`) | Power / Gauge (`mW`) | `15 N` Output (`mV`) | Recommendation |
|---:|---:|---:|---:|---:|---:|---|
| `350 Ω` | `5.0 V` | `14.29` | `71.4` | `17.86` | `5.978` | Acceptable on thick metal; higher heating |
| `350 Ω` | `3.3 V` | `9.43` | `31.1` | `7.78` | `3.946` | Lower power alternative |
| **`1,000 Ω`** | **`5.0 V`** | **`5.00`** | **`25.0`** | **`6.25`** | **`5.978`** | **Recommended default (`~2.86×` less heating vs. `350 Ω`!)** |
| `1,000 Ω` | `3.3 V` | `3.30` | `10.9` | `2.72` | `3.946` | Ultra-low-drift option |

---

## 3. `LDT0-028K` Piezo High-Z Buffer & `1 ms` Hardware-ISR Circuit (`P-4`)

The **TE Connectivity `LDT0-028K`** piezo film (`480 pF` typical, `370–620 pF` range) acts as a charge/voltage generator in series with `C_piezo`.

### Input Load Resistor & High-Pass Corner Frequency ($f_c = \frac{1}{2\pi R_{\text{in}} C_{\text{piezo}}}$)

| `R_in` Bleed Resistor | `f_c` @ `620 pF` | `f_c` @ `480 pF` (typ) | `f_c` @ `370 pF` | Suitability |
|---:|---:|---:|---:|---|
| `1 MΩ` | `256.7 Hz` | `331.6 Hz` | `430.1 Hz` | **Too high** — attenuates gentle contact onset and slow slip |
| **`10 MΩ`** | **`25.7 Hz`** | **`33.2 Hz`** | **`43.0 Hz`** | **Recommended lower bound** (sharp contact/crack/slip edge, robust against humidity) |
| **`22 MΩ`** | **`11.7 Hz`** | **`15.1 Hz`** | **`19.6 Hz`** | **Recommended upper bound** (better low-frequency slip retention) |
| `100 MΩ` | `2.6 Hz` | `3.3 Hz` | `4.3 Hz` | Sensitive to flux residue, dust, and garage humidity leakage |

### Why Distal CMOS/JFET Buffering Is Mandatory
- **Op-amp input bias current error across `10 MΩ`:**
  - **CMOS / JFET input (`I_b ≈ 10 pA`):** `10 pA × 10 MΩ =` **`0.100 mV` DC offset** (clean, negligible).
  - **Standard BJT input (`I_b ≈ 50 nA`):** `50 nA × 10 MΩ =` **`500.0 mV` DC offset** (rail/threshold saturation — **DO NOT USE**).
- **Unbuffered cable capacitive attenuation** (across `~0.5–1.0 m` harness @ `~100 pF/m`):
  - `50 pF` cable capacitance: **`9.4%` signal loss** (`480 pF` typ) / **`11.9%`** (`370 pF` min).
  - `100 pF` cable capacitance: **`17.2%` signal loss** (`480 pF` typ) / **`21.3%`** (`370 pF` min) — plus severe `24 V` motor PWM capacitive pickup.

### Mandatory Protection & Layout Rules
1. **Overvoltage clamp:** Unloaded piezo taps/drops can spike **`> 20 V`**. Place **`10–47 kΩ` series current-limiting resistor** ahead of a **low-leakage dual Schottky diode clamp** (to `3.3 V` / `GND`) or low-capacitance TVS directly at the connector pad.
2. **PCB guard ring:** Surround the high-Z node (`LDT0-028K` pad → `R_in` → op-amp `+`) with a driven guard ring connected to the unity-gain buffer output (or clean `GND` shield on inner layer); clean solder flux thoroughly (`IPA` rinse) and optionally conformal-coat for `72 h+` garage humidity.
3. **Threshold / window comparator → `EXTI`:** Follow the buffer with a fast push-pull or open-collector comparator (`+` hysteresis) driving an active-low `ISR_N` line across `J5` directly into an MCU hardware external interrupt (`≤ 1 ms` latency triggering `SoftCloseStateMachine` contact stop / crack abort).
4. **Shield grounding:** Terminate the `J5` high-flex cable shield to chassis/analog `GND` at **one end only** (controller side) to avoid ground-loop currents from motor returns.

---

## 4. `G11-FTO` Bench Calibration & Verification Checklist

1. **Zero-load stability:** Measure `G11-FTO` bridge output over `10 min` idle warm-up at `25 °C` and `45 °C`; confirm thermal drift `< 0.05 N` equivalent after tare.
2. **Dead-weight curve fit:** Load `0.05 → 15.0 N` in [`../tools/tactile-cal/index.html`](../tools/tactile-cal/index.html) (`G11-FTO` default foil strain-gauge mode) to fit scale (`mV/N`), linearity, pad stiffness `k`, and clean/dusty `μ` vs. the `11.04 N/pad` requirement; export JSON directly into `SoftCloseStateMachine`.
3. **Piezo `1 ms` ISR timing:** Tap the passive waffle pad with a soft/rigid probe while capturing buffered output + `ISR_N` on an oscilloscope; verify **`≤ 1–2 ms`** stop latency before slower ADC filtering responds (`B3` check in [`bench_build_pack_g3_g15_g11.md`](bench_build_pack_g3_g15_g11.md)).
4. **Cross-`J5` PWM immunity test:** Cycle `J4–J6` motor drivers at `3 A` PWM while sweeping `J5` through full **`320.0°`** range; confirm **zero false `ISR_N` trips** and bridge noise stays well below the `0.50 N` (`199 µV`) contact gate.
5. **Egg/fragile grasp gate:** Execute `≥ 60` mixed compliant grasps (`0` fractures → `≲ 5%` failure rate at `95%` confidence; remains **OPEN GATE `G11`**).

---

## 5. Related Repo References
- [`../cad/tx101_g11_fto_strain_finger.py`](../cad/tx101_g11_fto_strain_finger.py) & [`../cad/README.md`](../cad/README.md) §7
- [`../tools/tactile-cal/index.html`](../tools/tactile-cal/index.html) (`G11-FTO` dead-weight calibration tool)
- [`../DESIGN.md`](../DESIGN.md) §§1, 6, 9 (`J5 320.0°`, `Gp3`, `Gp4`, `P-4`, `G6`, `G11`)
- [`../BOM.md`](../BOM.md) (`LDT0-028K`, `TCA9548A`, `Dragon Skin 10 NV`)
- [`bench_build_pack_g3_g15_g11.md`](bench_build_pack_g3_g15_g11.md)
- [`ip_legal_and_fto_screening.md`](ip_legal_and_fto_screening.md)
