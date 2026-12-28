# TX-101 Rev 3.3f — `G2` & `G3` Vendor RFQ Pack (`PO-1` Unblocker)

> **Status:** `HOLD_PRE_PO` (`PO-1` in progress) — Ready-to-send US vendor RFQ templates.
> **Rule:** **Zero invented quotes, lead times, or SKUs.** All technical thresholds below come directly from [`DESIGN.md`](../DESIGN.md), [`BOM.md`](../BOM.md), and [`stage1_bench_cart_verified.md`](stage1_bench_cart_verified.md). Do **not** order Branches B/C alongside Branch A.

---

## 1. `G3` RFQ — Branch A Primary Ferrite PMDC Motor (`J1–J3`, `50.4:1` Default)

**US OEM Targets:**
- **AMETEK Pittman** (*LO-COG* `14201` / `9234` / `9434` series w/ rear shaft or optical encoder)
- **Groschopp** (`PM60` / `PM80` + inline planetary gearhead)
- **Bodine Electric** (`24 V DC` inline planetary)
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

**Verified Catalog Models to Quote:**
- **Miki Pulley:** `BXW-02-10L` (`0.25 N·m`, `24 V DC`) or `BXW-03-10` / `BXW-03-12` (`0.50 N·m`, `24 V DC`, `~56 mm` OD)
- **Ogura Industrial:** `MCNB-2` (`~0.20–0.25 N·m`, `24 V DC`) or `MCNB-5` (`~0.50 N·m`, `24 V DC`)
- **KEB America:** `Combistop` Size `08` (`0.30–0.50 N·m`, `24 V DC`)

**Qty to Quote:** `2` evaluation units (`J2` + `J3`) + `100`-unit / `1,000`-unit budget tier.

### Copy-Paste RFQ Email (`G2`)

> **Subject:** RFQ — Non-PM Spring-Applied 24 V DC Holding Brake (0.25–0.50 N·m) — Qty 2 Eval + 100/1k
>
> Hello Sales / Applications Engineering,
>
> We are selecting a compact **power-off (fail-safe) holding brake** for the shoulder (`J2`) and elbow (`J3`) axes of our open-source 6-DOF robot arm (TX-101, Apache-2.0). Please quote **qty 2 evaluation units** plus indicative **qty 100** and **qty 1,000** pricing and US lead time for:
>
> - **Miki Pulley:** `BXW-02-10L` / `BXW-03-10` / `BXW-03-12` *(or **Ogura** `MCNB-2` / `MCNB-5`, or **KEB** `Combistop` Size `08`)*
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
| `G3` | *(TBD — Pittman)* | — | Ferrite, `Kt=`, `N_plan=` | — | — | — | — | `AWAITING_RFQ` |
| `G3` | *(TBD — Groschopp)* | — | Ferrite, `Kt=`, `N_plan=` | — | — | — | — | `AWAITING_RFQ` |
| `G3` | *(TBD — Bodine)* | — | Ferrite, `Kt=`, `N_plan=` | — | — | — | — | `AWAITING_RFQ` |
| `G2` | *(TBD — Miki Pulley)* | `BXW-02-10L` / `03-10` | Non-PM, `0.25/0.50 N·m` | — | — | — | — | `AWAITING_RFQ` |
| `G2` | *(TBD — Ogura)* | `MCNB-2` / `MCNB-5` | Non-PM, `0.25/0.50 N·m` | — | — | — | — | `AWAITING_RFQ` |
| `G2` | *(TBD — KEB)* | `Combistop 08` | Non-PM, `0.3–0.5 N·m` | — | — | — | — | `AWAITING_RFQ` |
