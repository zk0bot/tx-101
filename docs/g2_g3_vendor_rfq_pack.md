# TX-101 Rev 3.3f — `G2` & `G3` Vendor RFQ Pack *(Stage-2 / Batch Production, Qty 100+)*

> **Status (`2026-12-30`): DECOUPLED FROM STAGE-1 PROTOTYPE TESTING.** Per Founder direction, **Stage-1 single-axis prototype testing uses 100% off-the-shelf Add-to-Cart parts** (`Anaheim BDPG-60-110-24V-3000-R15` + front-belt **`STEPPERONLINE SWB-03`** + `AMT212A/D-V` + `DRV8873H-Q1EVM` + `LAUNCHXL-F280049C`, zero custom shafts, zero RFQs) — see [`stage1_bench_cart_verified.md`](stage1_bench_cart_verified.md) §4. Use the copy-paste RFQ templates below **only when scaling to Stage-2 batch production (`Qty 100+ / 1k+`)** for lower unit cost and rear-shaft compaction.
> **Ferrite Ruling (2026-12-29 engineering ruling):** For **`J1–J3` drive motors**, strontium-ferrite is a **recorded preference, NOT a binding gate** (if a passing bench sample uses NdFeB, record deviation honestly — never claim rare-earth-free). For **`G2` holding brakes**, **strictly non-PM / rare-earth-free IS BINDING** (protects `0 W` hold claim).
> **Rule:** **Zero invented quotes, lead times, or SKUs.** All technical thresholds below come directly from [`DESIGN.md`](../DESIGN.md), [`BOM.md`](../BOM.md), and [`stage1_bench_cart_verified.md`](stage1_bench_cart_verified.md). Do **not** order Branches B/C alongside Branch A.

---

## 1. `G3` RFQ — Branch A Primary Ferrite PMDC Motor (`J1–J3`, `50.4:1` Default)

**US OEM Targets:**
- **AMETEK Pittman** (*LO-COG* **`14201` / `14202` / `14203`**, `2.125" / 54 mm` OD, ceramic ferrite, skewed low-cogging armature, body lengths **`75.01 / 81.36 / 94.06 mm`**, bare mass **`~0.85–1.28 kg` (`30–45+ oz`)** — *prefer **`14201` (`~0.85 kg`)** over `14203` (`~1.28 kg`) on turret inertia!*, `1/4"` shaft, `Kt = 0.026–0.134 N·m/A` [`3.72–18.93 oz-in/A`] across high windings, opt. `E30` enc `+57 g` — **best fit!**; *eliminated: `14203S009`, `Kt = 4.63 oz-in/A = 0.0327 N·m/A` < `0.058` floor*; `9434` `40 mm` OD borderline high-winding check; *eliminated: `9234` `33 mm` OD, `Kt ≈ 0.024–0.046 N·m/A` < `0.058` floor!*)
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
> 2. **Magnet Material:** **Strontium-ferrite (ceramic)** strongly preferred — *please state magnet material (non-ferrite will be recorded; supply-chain resilience preference)*
> 3. **Bare Motor Torque Constant:** `Kt ≥ 0.058 N·m/A` (target `~0.065 N·m/A`), bare continuous torque `≥ 0.12 N·m` at `≤ 2.0 A` continuous
> 4. **Inline Planetary Gearhead:** Ratio near **`14:1`** (acceptable `13.7:1 – 15.0:1`), metal gears, low backlash (`≤ 1.0°` preferred), rated output torque `≥ 2.5 N·m` peak / `≥ 1.6 N·m` continuous *(followed by an external `3.6:1` base-reduction belt stage `72T/20T` for `50.4:1` total — `422.4 mm` loop @ `C=140.0 mm`, or `354-3M-6` @ `C=105.1 mm` — separate from the `1:1` `24T/24T` `354-3M-6` upper coaxial coupler belt)*
> 5. **Rear Shaft Extension:** Double-ended shaft (preferred `4–8 mm` OD, straight) suitable for a `Same Sky AMT212B-V` capacitive encoder AND/OR a `24 V` spring-applied power-off holding brake
> 6. **Preferred Output Envelope:** `≤ 60 mm` OD (`52–58 mm` ideal), face-mount bolt circle drawing (STEP / 2D PDF)
>
> Please include in your reply: exact MPN, datasheet PDF (`Kt`, `Ke`, `R`, `L`, `I_cont`, `I_stall`, mass, rotor inertia, thermal resistance), gearhead backlash/efficiency spec, unit price at qty 3/100/1k, MOQ, and current US lead time.
>
> Thank you!

### Acceptance Checklist (`G3` Freeze Gate)
- [ ] Magnet material confirmed (**strontium-ferrite** strongly preferred; record actual magnet type if non-ferrite)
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

---

## 4. Published US Retail Pricing Reality Check *(2026-12-29 Live Check — Not Formal Quotes)*

Live US distributor retail lookup exposed a major **Qty-1/3 industrial OEM list-price trap** vs TX-101's `$819–$1,371+` Mode-1 target, plus a verified low-cost US-stock `G2` bench candidate:

| Gate | Part / Family | Published US Retail Price *(Qty 1)* | US Channel / Stock Note | Implication for TX-101 BOM |
|---|---|---:|---|---|
| `G3` | **Anaheim `BDPG-60-110-24V-3000-R15` / `-R13`** (`15:1` / `13:1`, `60 mm` OD) | **`$210.00` ea** *(`~$163–$196` vol)* | Anaheim CA (`12 mm` shaft, `30 W`, `1.52 kg`) | **TOP US RFQ CANDIDATE (2026-12-30 screener!):** `R15` = `1.568 N·m` cont / `9.808 N·m` peak, `2.2 A`, `Kt_est=0.0764` (`T1(3.0 A) ≈ 9.1 N·m`); `R13` = `1.370 / 9.364 N·m`. Watch: **`1.52 kg` turret mass + custom OEM rear shaft!** |
| `G3` | **Anaheim `BDPG-45-68-24V-3000-R14`** (`24 V`, `14:1`, `45 mm` OD) | **`~$130–$180` ea** | Anaheim CA (`12 W`, `0.8 A`) | **ELIMINATED for `G3` Branch A (2026-12-30):** `~75 oz-in` (`0.530 N·m`) rated / `342 oz-in` (`2.415 N·m`) peak — below `1.20 N·m` cont & `2.50 N·m` peak! |
| `G3` | **Anaheim `BDPG-36-57-24V-4200-R14`** (`24 V`, `14:1`) | **`$59.00` ea** | Anaheim CA (`134` stock, `36 mm` OD) | **ELIMINATED for `G3` Branch A (2026-12-30 datasheet check!):** rated `33.33 oz-in` (`0.235 N·m`) / peak `132 oz-in` (`0.932 N·m`), `7 W`, `0.52 A` rated, **NO rear shaft** (plain end-cap; custom OEM only) — **`~6.8×` below** `1.6 N·m` cont & **`~2.7×` below** `2.5 N·m` peak gearbox targets! |
| `G3` | **Bodine `24A4BEPM-60P2` (`#7403`)** | **`~$865.25` ea** *(`$2,595` for 3!)* | Industrial Motors / Motion `#07578980` (`~4 wk` factory lead) | **Disqualifies Qty-1/3 industrial retail** for sub-`$1,371` BOM; OEM volume quote only. |
| `G3` | **SuperDroid `IG42` `24 V` w/ encoder** | **`$53.95–$61.95` ea** | SuperDroid US stock (`~7,000 RPM` base, `3 PPR` mag enc) | Low-cost US stock — `Kt ≈ 0.0327 N·m/A` (< `0.058` floor), belongs to **Branches B/C (`1:24`/`1:49`)**. |
| `G3` | **RobotShop `42PG-775-13` (`24 V`, `1:13`)** | **`$43.95` ea** | RobotShop US stock (`2,983` stock, `630 RPM` nl) | **ELIMINATED for `G3` Branch A (2026-12-30 screener!):** `8,190 RPM` bare → **`Kt_est=0.0280 N·m/A`**, **`<13 A` rated**, **`24.5 A` stall**, `T1(3.0 A) ≈ 2.56 N·m < 6.0 N·m`! |
| `G3` | **SuperDroid `IG52-02/-04` `24 V` w/ enc.** | **`$134.00–$146.40` ea** | SuperDroid US stock (`52 mm` heavy-duty planetary) | **ELIMINATED for Branch A** (`1:19`: `285–290 RPM`, `Ke ≈ 0.037 < 0.058` floor, `<2.75 A` rated `> 2.0 A` budget, **`1.1–1.6 kg` / `2.5–3.5 lbs` ea** = `3.3–4.8 kg` ×3!). |
| `G2` | **Miki Pulley `BXW-02/03`** | **`$220–$430+` ea** *(`$440–$860+` ×2)* | Motion Industries (mostly factory order / quote) | Industrial-tier benchmark; blows up `$60–$110` brake line at Qty-1/2. |
| `G2` | **Ogura `MCNB-5` / `MCNB-2`** | **`$120–$250+` ea** | Authorized automation / Electromate | Mid-tier industrial quote; confirm OEM volume break. |
| `G2` | **Teknic `MPC023`** (`0.5 N·m`, `24 V`) | **`$219.00` ea** | Teknic US stock (`~3-day` ship) | Fast-ship US reference benchmark (`0.5 N·m`). |
| `G2` | **Inertia Dynamics `MPC023-24-015`** | **`$225.00` ea** | Automation 4 Less NC stock (`0.8 N·m`, `0.34 A`, `8.1 W`) | Slightly over `B6` `4–8 W/ea` budget (`+0.1 W`). |
| `G2` | **`STEPPERONLINE SWB-01`** (`24 V`, `0.25 N·m`) | **`$17.88–$31.53` ea** *(`$36–$63` ×2!)* | US warehouse stock (Class F, **`5.0 W` @ `20 °C`**, `Ø5H8 mm`, `~0.2 kg`, `5,000 RPM`, UL3266 `22 AWG` `400 mm` leads) | **Top low-cost Stage-1 bench candidate** (dead-center of `B6` `4–8 W/ea`). `t_eng`/`t_rel` & coil `L`/`R` **not published** (`R_calc = 115.2 Ω`, `I_calc = 0.208 A`) — run 10-min LCR + scope `t_eng` check + `Ø5H8` adapter on bench! |
| `G2` | **`STEPPERONLINE SWB-03`** (`24 V`, `2.0 N·m`) | **`$32.67` ea** *(reseller `~$61.62`)* | Official StepperOnline store (`$32.67` new / `$33.33` open-box) | Stage-1 front `3.6:1` belt-stage brake (`6.12 N·m` hold; `11.5 W` → test `12 V` PWM economizer) |

*Zero invented quotes: all figures above are published retail/distributor listings observed 2026-12-29; formal Qty-3/100/1k RFQ confirmation remains required to close `PO-1`.*

---

## 5. Priority Next-Round Bench & Vendor Questions *(Sprint 20–21 — 2026-12-29 Engineering Review + 2026-12-30 Live Check)*

1. ~~**Anaheim Automation `BDPG-36-57-24V-4200-R14`**~~ — **ELIMINATED for `G3` Branch A (2026-12-30 Live Datasheet Verification):**
   - Earlier `$59` / `134` stock screening relied on an inferred `Kt = 0.0546 N·m/A` proxy (`6.08–6.20 N·m` @ `3.0 A`). Direct datasheet inspection (`anaheimautomation.com`) on `2026-12-30` proves this `36 mm` commercial unit is **`24 V DC`, `14:1`, `260 RPM` rated, `33.33 oz-in` (`0.235 N·m`) rated / `132 oz-in` (`0.932 N·m`) peak, `7 W`, `0.52 A` rated, `8 mm` output shaft, and NO standard rear shaft extension** (plain end-cap; custom OEM mod required).
   - With TX-101's `3.6:1 × 0.85` external belt, that yields only **`~0.72 N·m` continuous / `~2.85–3.35 N·m` peak** at the joint — **`~6.8×` below** `G3` continuous (`1.6 N·m` gearbox) and **`~2.7×` below** `G3` peak (`2.5 N·m` gearbox / `6.0 N·m` joint `T1(3.0 A)`). **Do NOT order for `G3` Branch A!** Only a higher-power Anaheim `BDPG-42/52` series (if offered with rear shaft & `≥ 40 W`) warrants RFQ.
2. **AMETEK Pittman `LO-COG 14201-03`:**
   - Public datasheet for `14201S002` shows `Kt = 0.0525 N·m/A` (ceramic confirmed, below `0.058` proxy!). Confirm exact **`14201-03` `Kt`**, rear shaft diameter, and Qty-1/3/100 pricing. *(Note: `14204` clears `0.0612 N·m/A` but motor-only surplus runs `~$488`.)*
3. **Anaheim `BDPG-60-110-24V-3000-R15` / `-R13` (`$210` qty 1 / `~$163–$196` vol — NEW TOP SUB-`$210` US `G3` RFQ CANDIDATE!):**
   - Full physics screening matrix generated by [`software/tx101_g3_motor_screener.py`](../software/tx101_g3_motor_screener.py) → [`docs/g3_g2_screening_matrix.json`](g3_g2_screening_matrix.json).
   - `R15` (`15:1`, `30 W`, `2.2 A`, `1.52 kg` / `3.36 lbs`, `12 mm` shaft) publishes `222 oz-in` (`1.568 N·m`) rated / `1,389 oz-in` (`9.808 N·m`) peak, `Kt_est=0.0764` (`T1(3.0 A) ≈ 9.1 N·m`). Ask Anaheim: (a) custom rear-shaft option & MOQ/lead time, (b) published `Kt`/`R`/`I_0` curve, (c) magnet material (record either way — 2026-12-29 engineering ruling).
   - **Sprint 23 MuJoCo `4.2.0` Turret-Mass Audit (`simulation/tx101_g3_turret_mass_sweep.py` → `simulation/g3_turret_mass_sweep_results.json`):** `1.52 kg × 2` in the turret (`3.54 kg` turret) + `1.52 kg` in the base gives **`0.000000 N·m` delta** on `J2`/`J3` gravity holding torque, **`M_11` only `+3.8%`** (`0.1040 → 0.1080 kg·m²`, `90°` `1.0 s` slew `0.679 N·m` = `14.4%` of `4.72 N·m` cont), **`H3` lateral blunt impact `+1.9%`** (`91.02 → 92.77 N` vs `280 N` ISO/TS 15066 ceiling @ `0.5 m/s`), and **improves static anti-tip** (`COM_x` drops `100.1 → 58.9 mm`, inside `65 mm` base radius, static `clamp_pull` `16.21 → 0.00 N`; desk clamp still required for dynamic bumps!). Remaining physical trade-offs: **`60 mm` OD / `12 mm` shaft** faceplate mount check in `G6` CAD and `~6.8+ kg` portability mass.
4. ~~**RobotShop `42PG-775-13` (`24 V`, `1:13`, `$43.95`, `2,983` stock)**~~ — **ELIMINATED for `G3` Branch A (2026-12-30 Live Spec Check):**
   - `630 RPM` no-load @ `1:13` = `8,190 RPM` bare → **`Kt_est = 0.0280 N·m/A`**, **`<13 A` rated**, **`24.5 A` stall**, `0.7 A` no-load → **`T1(3.0 A) ≈ 2.56 N·m < 6.0 N·m`!** Over-draws `DRV8873H` `10 A` peak driver & `2.0 A` continuous budget. *(Removed from Bench-Kit-First order table!)*
