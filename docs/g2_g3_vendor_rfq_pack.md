# TX-101 Rev 3.3f — `G2` & `G3` Vendor RFQ Pack (`PO-1` Unblocker)

> **Status:** `HOLD_PRE_PO` (`PO-1` in progress) — Ready-to-send US vendor RFQ templates.
> **Rule:** **Zero invented quotes, lead times, or SKUs.** All technical thresholds below come directly from [`DESIGN.md`](../DESIGN.md), [`BOM.md`](../BOM.md), and [`stage1_bench_cart_verified.md`](stage1_bench_cart_verified.md). Do **not** order Branches B/C alongside Branch A.

---

## 1. `G3` RFQ — Branch A Primary Ferrite PMDC Motor (`J1–J3`, `50.4:1` Default)

**US OEM Targets:**
- **AMETEK Pittman** (*LO-COG* **`14201` / `14202` / `14203`**, `54 mm` OD, ceramic ferrite, body lengths `75.0 / 81.4 / 94.1 mm`, `1/4"` shaft, `Kt = 0.026–0.134 N·m/A` across high windings — **best fit!**; *eliminated: `14203S009`, `Kt = 4.63 oz-in/A = 0.0327 N·m/A` < `0.058` floor*; `9434` `40 mm` OD borderline high-winding check; *eliminated: `9234` `33 mm` OD, `Kt ≈ 0.024–0.046 N·m/A` < `0.058` floor!*)
- **Groschopp** (**`PM6013 #1012`** `24 V DC` `0.16 N·m` cont @ `2,650 RPM` `~44 W` / **`PM6015 #1001`** `24 V DC` `0.23 N·m` cont @ `2,400 RPM` `~57 W` + **`PL52` / `PL73`** inline planetary gearhead)
- **Bodine Electric** (**`24A4-60P #7403`** `13:1` planetary, `60 mm` TENV Class F, `197 RPM`, `2.3 N·m` cont / `15 N·m` peak — confirm exact `I_rated`, `Kt`, rear shaft; base `24A0BEPM` publishes `Kt = 8.3 oz-in/A = 0.0586 N·m/A`, `R = 8.7 Ω`, `1.2 A` @ `2,500 RPM`, `0.056 N·m`)
- **ElectroCraft** · **Allied Motion**

**Qty to Quote:** `3` evaluation units + `100`-unit / `1,000`-unit budget tier (for garage-robotics BOM scaling).

### Copy-Paste RFQ Email (`G3`)

> **Subject:** RFQ — 24 V DC Strontium-Ferrite PMDC Gearmotor (~14:1 Planetary, Rear Shaft) — Open-Source Robot Arm (Qty 3 + 100/1k)
>
> Hello Sales / Applications Engineering,
>
> We are sourcing the primary `24 V DC` drive motor for TX-101, an Apache-2.0 open-source 6-DOF robot arm. Please quote **qty 3 evaluation units** (plus indicative **qty 100** and **qty 1,000** pricing and lead time) for a catalog or standard-build motor meeting these requirements:
>
> 1. **Voltage & Winding:** `24 V DC` nominal (driven by `DRV8873H` H-bridge, `10 A` peak, `20–25 kHz` PWM)
> 2. **Magnet Material:** **Strontium-ferrite (ceramic)** — *strictly NO NdFeB/rare-earth magnets* (supply-chain resilience requirement)
> 3. **Bare Motor Torque Constant:** `Kt ≥ 0.058 N·m/A` (target `~0.065 N·m/A`), bare continuous torque `≥ 0.12 N·m` at `≤ 2.0 A` continuous
> 4. **Inline Planetary Gearhead:** Ratio near **`14:1`** (acceptable `13.7:1 – 15.0:1`), metal gears, low backlash (`≤ 1.0°` preferred), rated output torque `≥ 2.5 N·m` peak / `≥ 1.6 N·m` continuous *(followed by an external `3.0:1` or `3.6:1` base-reduction belt stage for `42.0:1` / `50.4:1` total — `388.94 mm` loop class — separate from the `1:1` `24T/24T` `354-3M-6` upper coaxial coupler belt)*
> 5. **Rear Shaft Extension:** Double-ended shaft (preferred `4–8 mm` OD, straight) suitable for a `Same Sky AMT212B-V` capacitive encoder AND/OR a `24 V` spring-applied power-off holding brake
> 6. **Preferred Output Envelope:** `≤ 60 mm` OD (`52–58 mm` ideal), face-mount bolt circle drawing (STEP / 2D PDF)
>
> Please include in your reply: exact MPN, datasheet PDF (`Kt`, `Ke`, `R`, `L`, `I_cont`, `I_stall`, mass, rotor inertia, thermal resistance), gearhead backlash/efficiency spec, unit price at qty 3/100/1k, MOQ, and current US lead time.
>
> Thank you!

### Acceptance Checklist (`G3` Freeze Gate)
- [ ] Confirmed **strontium-ferrite** (no rare-earth surcharge or export dependency)
- [ ] Bare `Kt ≥ 0.058 N·m/A` & `I_cont ≤ 2.0 A` for `≥ 0.12 N·m` continuous
- [ ] Inline planetary ratio `13.7–15.0:1` (matches Branch A `50.4:1` belt math)
- [ ] Rear shaft diameter compatible with `AMT212B-V` sleeves (`2–8 mm`) or `G2` brake hub
- [ ] STEP + 2D datasheet received; quote + US lead time recorded in `stage1_bench_cart_verified.md`

---

## 2. `G2` RFQ — Non-PM Spring-Applied `24 V DC` Power-Off Holding Brake (`J2` / `J3`)

**Verified Catalog Models & Published `24 V DC` Datasheet Specs** *(US channel: **Miki Pulley USA**, Plymouth MN, `1-763-546-4300`; **Ogura Industrial**; **KEB America**)*:

| Vendor & Model | Static Torque | Coil `R` (`20 °C`) | Power (`W` ea / `×2`) | Standard Bore (`mm`) | OD / Height (`mm`) | Timing (`pull-in / release`) | `B6` `4–8 W/ea` Fit |
|---|---:|---:|---:|---|---|---|---|
| **Miki Pulley `BXW-02-10L`** | **`0.25 N·m`** | `87.3 Ω` | `6.6 W` (`13.2 W`, `0.275 A`) | `5.5 / 6 / 6.35 / 7` H7 press-fit *(no keyway)* | `47.0 / 32.0` | `8 ms / 15 ms` | **PASS** *(Class F)* |
| **Miki Pulley `BXW-03-10`** | **`0.50 N·m`** | `64.0 Ω` | `9.0 W` (`18.0 W`) | `6 / 6.35 / 7.5 / 8` H7 | `56.0 / 32.0` | `25 ms / 25 ms` | Watch (`+1 W/ea`; verify PWM economizer) |
| **Ogura `MCNB-2G / 2GR`** | `0.20 N·m` | `~135 Ω` | `4.2–5.0 W` (`8.4–10 W`) | `8 mm` D-cut / set-screw | compact | *(confirm datasheet)* | **PASS** *(lower torque margin)* |
| **Ogura `MCNB-5G / 5GR`** | **`0.50 N·m`** | `~89 Ω` | `6.5–7.0 W` (`13–14 W`) | `8 mm` D-cut / set-screw | compact | *(confirm datasheet)* | **PASS** *(top `0.5 N·m` fit!)* |
| **KEB `Combistop 08` Size `0B`** | **`0.30 N·m`** | `~96 Ω` *(calc)* | `6.0 W` (`12.0 W`) | `≤ 8 mm` | `~40.0` OD | *(confirm datasheet)* | **PASS** *(compact Class B)* |
| **KEB `Combistop 08` Size `00`** | `0.5–2.0 N·m` | `~38–48 Ω` *(calc)* | `10–15 W` (`20–30 W`) | `10 mm` | `~59.5` OD | *(confirm datasheet)* | Over `B6` budget w/o economizer |

*(Note: verify coil inductance `L` and fast-decay Zener/TVS engage time `t_eng` with each vendor quote before closing `G4`.)*

**Qty to Quote:** `2` evaluation units (`J2` + `J3`) + `100`-unit / `1,000`-unit budget tier.

### Copy-Paste RFQ Email (`G2`)

> **Subject:** RFQ — Non-PM Spring-Applied 24 V DC Holding Brake (0.25–0.50 N·m) — Qty 2 Eval + 100/1k
>
> Hello Sales / Applications Engineering,
>
> We are selecting a compact **power-off (fail-safe) holding brake** for the shoulder (`J2`) and elbow (`J3`) axes of our open-source 6-DOF robot arm (TX-101, Apache-2.0). Please quote **qty 2 evaluation units** plus indicative **qty 100** and **qty 1,000** pricing and US lead time for:
>
> - **Miki Pulley:** `BXW-02-10L` (`0.25 N·m`, `6.6 W`, `0.275 A`) or `BXW-03-10` (`0.50 N·m`, `9.0 W`) *(or **Ogura** `MCNB-5G/5GR` `0.50 N·m`, or **KEB** `Combistop 08` Size `0B` `0.30 N·m`)*
>
> Key required parameters:
> 1. **Topology:** **Non-permanent-magnet (no rare-earth), spring-applied, electro-magnetically released** friction holding brake (fails **LOCKED** on `24 V` loss / E-stop)
> 2. **Static Holding Torque:** `0.25 – 0.50 N·m` (mounted on the high-speed motor side ahead of our `3.6:1`–`50.4:1` reduction)
> 3. **Coil Supply:** `24 V DC` — please state exact coil resistance `R`, inductance `L`, steady-state power `W`, and max engage/release times (ms) with freewheel diode vs Zener/TVS fast-decay clamp (needed for `G4` E-stop stopping-time calculation)
> 4. **Envelope & Bore:** Standard bore options (`4–12 mm` keyed/D-bore hub), OD `≤ 60 mm`, mass, and 2D/STEP CAD
>
> Thank you!

### Acceptance Checklist (`G2` Freeze Gate)
- [ ] Datasheet confirms **non-PM spring-applied** friction (no magnet demag/detent risk)
- [ ] Static torque `0.25–0.50 N·m` verified ≥ worst-case static back-drive torque on motor shaft (`~0.10–0.14 N·m` w/ `500 g` payload → `≥ 1.8×–3.5×` margin)
- [ ] Exact coil `R`, `L`, `W`, and fast-decay engage time `t_eng` (ms) received for `G4` safety relay sizing
- [ ] Hub bore matches confirmed `G3` motor rear shaft (or machined bushing adapter specified)

---

## 3. Quote Comparison Sheet *(Fill Upon Vendor Replies)*

| Gate | Vendor | Exact MPN | Key Verified Spec | Qty 2/3 Eval ($) | Qty 100 ($) | Qty 1k ($) | Lead Time | Status |
|---|---|---|---|---:|---:|---:|---|---|
| `G3` | *(TBD — Pittman)* | `14202` / `14203` *(excl. `14203S009`)* | Ferrite, `Kt=`, `N_plan=` | — | — | — | — | `AWAITING_RFQ` |
| `G3` | *(TBD — Groschopp)* | `PM6015 #1001` / `PM6013 #1012` + `PL52/PL73` | Ferrite, `Kt=`, `N_plan=` | — | — | — | — | `AWAITING_RFQ` |
| `G3` | *(TBD — Bodine)* | `24A4-60P #7403` | Ferrite, `13:1`, `2.3 N·m` cont, `Kt=` | — | — | — | — | `AWAITING_RFQ` |
| `G2` | *(TBD — Miki Pulley)* | `BXW-02-10L` / `03-10` | Non-PM, `0.25/0.50 N·m`, `6.6/9.0 W` | — | — | — | — | `AWAITING_RFQ` |
| `G2` | *(TBD — Ogura)* | `MCNB-2G/R` / `MCNB-5G/R` | Non-PM, `0.20/0.50 N·m`, `4.2–7 W` | — | — | — | — | `AWAITING_RFQ` |
| `G2` | *(TBD — KEB)* | `Combistop 08` (`0B`) | Non-PM, `0.30 N·m`, `6.0 W` | — | — | — | — | `AWAITING_RFQ` |
