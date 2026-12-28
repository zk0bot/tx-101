# TX-101 `G8` — 6-Channel `DRV8873HPWPRQ1` Carrier PCB Layout & Thermal Rules

> **Status: `SIM_SCREENING_ONLY` — `OPEN GATE G8`.**
> This document encodes public-domain thermal-spreading, IPC-2221 trace-width, PowerPAD solder-stencil, star-ground, and camera-glare optical hygiene rules grounded strictly in [`DESIGN.md`](../DESIGN.md) §4, [`../software/tx101_pcb_thermal_audit.py`](../software/tx101_pcb_thermal_audit.py), [`../software/tx101_thermal_guard.py`](../software/tx101_thermal_guard.py), and the offline calculator [`../tools/pcb-tactile-calc/index.html`](../tools/pcb-tactile-calc/index.html). **Zero SKUs or unit prices are invented here.** Actual Gate `G8` closure requires `≥ 20 pcs` distributor stock verification and thermocouple/FLIR measurement on the fabricated board (`RθJA ≤ 35.0 °C/W`). **`G0-IP` clean:** public-domain thermal/PCB engineering physics; experimental open-source hardware (not ISO/FCC/CE/UL certified).

---

## 1. Recommended Carrier Stackup (Lead Recommendation First)

**Recommended baseline:** **4-layer FR-4 (`1.60 mm`), `2 oz` outer Cu / `1 oz` inner GND planes, `16× 0.30 mm` plated thermal vias per driver**, with **asymmetric copper allocation** giving `J2` and `J3` **`≥ 30 cm²`** each (above the **`26.42 cm²`** still-air minimum for `RθJA ≤ 35.0 °C/W`).

**Why this beats alternatives:**
- **Versus compact `18 cm²`/driver still-air (`4L 2oz 16v`):** Physics makes `18 cm²` impossible in still air because the isothermal convection floor alone (`1 / ((9.5 + 6.5) × 18×10⁻⁴)`) is already **`34.72 °C/W`** before counting `RθJC`, solder voids, or radial spreading (`45.68 °C/W` modeled, `147.50 °C` @ `3.0 A / 55 °C`).
- **Versus `2`-layer `1 oz` no-via (`77.21 °C/W`):** Unacceptable — hits `211.35 °C` @ `3.0 A / 55 °C` and forces derating down to **`1.977 A`**, below Branch A clamp needs.
- **Versus `4`-layer `1 oz` still-air (`33.68 cm²` min):** Requires `27%` more board area per high-current channel than `2 oz` outer Cu (`26.42 cm²`), increasing enclosure footprint.
- **Compact-board escape hatch:** If enclosure volume forces **`18 cm²`/driver**, add quiet enclosure airflow (`~1 m/s`, `h_top = 16 / h_bot = 11 W/(m²·K)` → **`15.19 cm²`** min, **`31.35 °C/W` / `118.49 °C` PASS** at `18 cm²` on `4L 2oz 16v`) or bond a silicone thermal pad to TX-101's `0.187"` `6061-T6` base plate.

---

## 2. Verified `tx101_pcb_thermal_audit.py` Screening Summary

Reproduce directly via `python software/tx101_pcb_thermal_audit.py`. Single package/solder/pin-breakout neck offset calibrated to **`3.8148 °C/W`** so the TI `SLVSET1` `4L 1 oz 16-via 57.76 cm²` (`76 × 76 mm`) reference matches **`27.80 °C/W`** (`111.30 °C` @ `3.0 A / 55 °C`, `R_DS(on)_hot = 0.225 Ω`) exactly.

| Stackup / Case | `Cu` Area (`cm²`) | `h_tot` (`W/m²·K`) | `RθJA` (`°C/W`) | Conv. Floor (`°C/W`) | `Tj` @ `3 A / 55 °C` | `I_cap` @ `55 °C` (`A`) | Status |
|---|---:|---:|---:|---:|---:|---:|---|
| `ti_slvset1_ref_4l_1oz_16v_58cm2` | `57.76` | `16.0` | **`27.80`** | `10.82` | `111.30 °C` | `3.000` | **PASS (Anchor)** |
| `2l_1oz_0v_18cm2_compact` | `18.0` | `16.0` | `77.21` | `34.72` | `211.35 °C` | `1.977` | FAIL (Overload) |
| `2l_1oz_12v_18cm2_compact` | `18.0` | `16.0` | `53.82` | `34.72` | `163.99 °C` | `2.374` | FAIL (Overload) |
| `2l_2oz_12v_18cm2_compact` | `18.0` | `16.0` | `47.45` | `34.72` | `151.10 °C` | `2.530` | FAIL (Overload) |
| `4l_1oz_12v_18cm2_compact` | `18.0` | `16.0` | `50.77` | `34.72` | `157.82 °C` | `2.445` | FAIL (Overload) |
| `4l_2oz_16v_18cm2_compact` | `18.0` | `16.0` | `45.68` | `34.72` | `147.50 °C` | `2.580` | FAIL (Derate) |
| `2l_2oz_16v_30cm2_still` | `30.0` | `16.0` | `33.75` | `20.83` | `123.34 °C` | `3.000` | **PASS** |
| `4l_1oz_16v_30cm2_still` | `30.0` | `16.0` | `37.14` | `20.83` | `130.20 °C` | `2.864` | FAIL (Derate) |
| `4l_2oz_16v_30cm2_still` | `30.0` | `16.0` | **`32.31`** | `20.83` | **`120.44 °C`** | **`3.000`** | **PASS** |
| `4l_2oz_16v_40cm2_still` | `40.0` | `16.0` | **`27.43`** | `15.62` | **`110.54 °C`** | **`3.000`** | **PASS** |
| `4l_1oz_12v_18cm2_breeze_1ms` | `18.0` | `27.0` | `36.19` | `20.58` | `128.28 °C` | `2.902` | FAIL (Derate) |
| `4l_2oz_16v_18cm2_breeze_1ms` | `18.0` | `27.0` | **`31.35`** | `20.58` | **`118.49 °C`** | **`3.000`** | **PASS** |

Minimum dedicated copper areas (`ceil`, `RθJA ≤ 35.0 °C/W`): **`26.42 cm²`** (`4L 2oz 16v` still), **`28.18 cm²`** (`2L 2oz 16v` still), **`33.68 cm²`** (`4L 1oz 16v` still), **`15.19 cm²`** (`4L 2oz 16v` + `~1 m/s` breeze).

---

## 3. Thermal Via-Farm & PowerPAD Stencil Rules

- **Via array:** Place **`16×` plated through-vias (`4 × 4` grid)** under the `3.2 × 4.4 mm` (`14.08 mm²`) HTSSOP-24 PowerPAD: **`0.30 mm` finished drill**, **`25 µm` (1 mil) IPC Class 2 Cu barrel**, **`0.8–1.0 mm` center pitch** (`R_vias = 9.79 °C/W` vs. `378.79 °C/W` for bare FR-4 core).
- **Solder wicking prevention:** Tent or plug vias from the underside (`VIPPO` / epoxy-filled if budget allows; otherwise tented bottom solder mask + segmented stencil apertures) so solder does not drain out of the PowerPAD during reflow.
- **Paste stencil window-pane:** Target **`50–65%` solder-paste coverage** split into a `2 × 2` or `3 × 3` window-pane aperture under the exposed pad — full `100%` paste causes package floating and open/bridged outer pins.
- **Keep bottom copper unbroken:** Avoid routing signal traces directly underneath the `J2`/`J3` PowerPADs on **Layer 2** and **Layer 4**; keep continuous ground-plane spokes directly tied to every thermal via.

---

## 4. High-Current Trace Widths (IPC-2221 Generic Formula)

Verified via `I = k · ΔT^0.44 · A^0.725` (`k = 0.048` external, `0.024` internal; `1 oz = 1.378 mil`, `2 oz = 2.756 mil`):

| Rail / Signal | Current (`A`) | `ΔT` (`°C`) | Layer | `1 oz` Min Width | `2 oz` Min Width | Layout Rule |
|---|---:|---:|---|---:|---:|---|
| Per-driver motor phases (`OUT1`/`OUT2`) | `3.0` | `10` | External | `1.37 mm` (`53.8 mil`) | **`0.68 mm` (`26.9 mil`)** | Use `≥ 1.0–1.5 mm` pours on `2 oz` to cut `I²R` copper heating |
| Per-driver motor phases (`OUT1`/`OUT2`) | `3.0` | `20` | External | `0.90 mm` (`35.3 mil`) | `0.45 mm` (`17.7 mil`) | Acceptable only for short pin neck-downs (`< 4 mm`) |
| Per-driver motor phases (inner routing) | `3.0` | `10` | Internal | `3.56 mm` (`140.0 mil`) | `1.78 mm` (`70.0 mil`) | Avoid inner phase routing unless poured as polygons |
| Shared `24 V` carrier bus trunk | `15.0` | `20` | External | `8.26 mm` (`325.3 mil`) | **`4.13 mm` (`162.7 mil`)** | Pour wide polygon directly from `P-2` downstream terminal |

---

## 5. Grounding, Kelvin `IPROPI` Sense & Decoupling Rules

1. **Star-ground separation (`PGND` vs. `AGND`):** Keep high-`di/dt` motor H-bridge return currents (`PGND`, `3–10 A` PWM edges) on a **dedicated return plane/pour** routed back to the bulk-capacitor negative bus bar. Route **MCU logic, `RS-485` (`2.0 Mbaud` `AMT21`), and `IPROPI` ADC grounds (`AGND`)** separately and tie `PGND` ↔ `AGND` at **one single net-tie point** directly beside the bulk input capacitors.
2. **Kelvin `IPROPI` / sense traces:** Route `IPROPI` resistor returns directly to each driver's PowerPAD/AGND reference pin (zero shared high-current motor trace length) so `2–3 A` motor drop does not corrupt current-limit / stall-timeout readings (`StallAndThermalGuard`).
3. **Per-driver decoupling:** Place a low-ESR `0.1 µF` ceramic + `10 µF` ceramic **within `< 3 mm`** of each `VM` pin, paired with local bulk storage (`≥ 100 µF` electrolytic per pair of channels), feeding the shared **`≥ 4,700 µF` `≥ 50 V` low-ESR bank downstream of K1 (`P-2`)** — see [`g15_chopper_electrical_notes.md`](g15_chopper_electrical_notes.md) and [`g4_estop_brake_notes.md`](g4_estop_brake_notes.md).
4. **Driver backup note:** Only **`DRV8873HPWPRQ1`** (`150 mΩ`, automotive `H`-suffix hardware pins; replaces NRND/EOL `DRV8873HPWPT`) is targeted here; SPI S-suffix `DRV8243SQDGQRQ1` and `DRV8874` remain **banned** per [`DESIGN.md`](../DESIGN.md) §4. Keep `nSLEEP`/`DISABLE` wired directly to the `P-2` force-guided E-stop pole.
5. **`RS-485` routing hygiene (`G10`):** Route `2.0 Mbaud` `AMT21` differential pair away from motor phase edges (`≥ 5 mm` spacing or orthogonal inner-layer crossing over solid GND plane) per [`../software/tx101_rs485_budget.py`](../software/tx101_rs485_budget.py).
6. **Camera-facing optical & privacy-detector hygiene *(real-bench lesson)*:**
   - **Shield / rear-face status LEDs:** Live tabletop runs showed unshielded red LEDs tinting light-colored arm parts pink at dusk and triggering false positives in classical Haar privacy detectors. Place carrier power/fault LEDs **on the rear (`-X`) face** or inside opaque light-pipe baffles well outside `top_cam` / `front_cam_tilt12` / `wrist_cam` FOV; add an optional DIP/jumper dark-mode LED cutoff for unattended overnight runs.
   - **Avoid symmetric eye-like fastener patterns on matte dark housings:** Symmetric circular 4-hole black servo horns near frame edges scored `0.81` as tiny false faces on CNN face detectors (YuNet). Prefer brushed/matte neutral finishes with asymmetric witness-pin chamfers rather than glossy black circular rosettes facing fixed cameras.
   - **Dark-hour `0 W` park instead of bright-LED illumination:** When ambient frame luminance drops below threshold (`mean_gray < 8.0`), transition into `LowLightBrakeParkStateMachine` (`paused_low_light` — motor disabled, non-PM spring brakes engaged at `0 W`, cameras released) and auto-resume only after bright hysteresis (`≥ 14.0`) + zero-drift `AMT21` check (`|sag| ≤ 5.0°`). See [`../software/tx101_dataset_guard.py`](../software/tx101_dataset_guard.py).

---

## 6. Physical Gate `G8` Closure Checklist

- [ ] Distributor stock verified (`≥ 20 pcs` **`DRV8873HPWPRQ1`** lead-free, active lifecycle; record date in `BOM.md`).
- [ ] Gerber/stackup quote confirms `2 oz` outer Cu (or enclosure breeze/chassis thermal pad added) + `0.30 mm` thermal via plating thickness (`≥ 25 µm` wall).
- [ ] Thermocouple / FLIR measurement of `J2` & `J3` at sustained `3.0 A` (`45 °C` & `55 °C` ambient) confirms **as-laid-out `RθJA ≤ 35.0 °C/W`** and `Tj ≤ 125.0 °C`.
- [ ] Scope + current-probe test confirms firmware `StallAndThermalGuard` cuts current to `0.0 A` within `3.0 s` (`2.0–5.0 s` window) during locked-rotor fault.
- [ ] `E-stop` (`K1` `P-2`) drop test confirms `nSLEEP`/`DISABLE` assertion and `V_bus < 33.0 V` downstream of K1 (cross-checked with `G15`).
