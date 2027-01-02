# TX-101 Stage-2B — `HYBRID_C211_PLUS` Live 99-Solid OCCT/MuJoCo Proof, Allied Brake Packaging & `106/106` Rear-Sled Architecture

> **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · Frozen Round-11 R2 `cad/tx101_concept_c_rev2_dome_study.py` **UNTOUCHED (`0` lines changed)** · Stage-1 Founder `HOLD` (`$0` spend) · Zero fabricated distributor quotes.

---

## 1. `HYBRID_C211_PLUS` Live 99-Solid OCCT + MuJoCo `4.2.0` Proof (`90/99 = 90.9%` Unchanged vs `C-Rev2.11`)

- **Geometry:** Exact `C-Rev2.11` links (`L1 = 161.3 mm`, `L2 = 182.0 mm`, `R = 473.8 mm`), stock **`426-3MGT-15`** & **`414-3MGT-09`** belts, stock spines & stock `u_shell`/`f_shell` (`f_sh_x0 = 50.5 mm`); upgrades ONLY 2 pulley pairs: **`el = 28T/40T` (`c = 0.700`)** + **`b3 = 20T/54T` (`384-3MGT-09`, `PLG52 >= 20T` compliant, reuses stock `20T` pinion SKU)**.
- **Live OCCT B-Rep:** **`99/99`** single-manifold solids (`10.3159 kg`), **`90/99 (90.9%)` unchanged vs `C-Rev2.11`**, **`0.0000 mm³`** across `4,851` zero-pose + `34,146` 9-pose ROM + **ALL `6` ISO 13050 corners** (`3` base + `3` elbow), **`0.0000 mm³`** exposed `dome_lid` `slot_belt_n`, `j3_belt_guard` max R = `129.8 mm` (`1.59 mm` rim wall).
- **Forearm-Shell `q3 = -115°` Clearance vs `C-Rev2.11`:** At stock `xi = 115.0 mm`, `z_hi = 21.17 mm` (**`3.158 mm` lower** than `C-Rev2.11`'s `24.328 mm` and **`20.2%` less** slot travel: `4.499 mm` vs `5.641 mm`), cutting `C-Rev2.11`'s `95.39 mm³` collision on unmodified `fore.f_shell_hi` (`f_sh_x0 = 50.5 mm`) down to **`0.0000 mm³` clash (`+0.2472 mm` nominal clear)**; retaining the Pre-G6 `f_sh_x0 = 54.0 mm` trim is still recommended for `>= 0.40 mm` dual-PC-ABS tolerance margin.
- **Belts (ISO 13050):** Base `384-3MGT-09` short+CD slack = **`+2.165 mm`** (`TIM = 9.86T`), Elbow `426-3MGT-15` short+CD slack = **`+0.597 mm`** (`TIM = 14.02T`, `wrap = 15.93°`).
- **Live MuJoCo `4.2.0` (`mjEQ_WELD = 0`):** `J2` **`73.1%`** (`3.375 N·m`), `J3` **`63.8%`** (`3.001 N·m`), `J4` `78.8%`, `3MGT` working FoS **`1.83× / 2.21× / 1.91×`** (`min 1.83×`), dome `I²R` **`30.9 W`** (12 V PWM brake hold), `H3` unreduced **`266.29 N <= 280 N`**, **`64/64`** Wegiel-30 grasp+transit, **`3/3`** zero-weld tasks PASS (`0` hits), `K_θ,J3 >= 95.6 N·m/rad` STO floor (`BENCH_TBD`).

---

## 2. Live 3D OCCT Allied Holding Brake Packaging Audit inside `Ø272 mm` Dome (BOTH `J2` & `J3`, US + Allied Lock #3)

> **COO Catch Closed:** SWB-01 / SWB-03 originate from STEPPERONLINE (not Ogura) and must be replaced by verified Allied non-PM spring-applied brakes for Stage-2B 0% China compliance.
> **Thermal Anchor:** HYBRID_C211_PLUS 30.9 W baseline includes 2x 1.25 W = 2.5 W brake hold power at 12 V PWM (28.4 W non-brake); full 24 V un-economized totals add 2*P_ea directly to 28.4 W.

| Brake Model & Origin | Static Torque | Dome Heat (12 V PWM / 24 V Full) | `HYBRID` J2/J3 FoS | `Ø272 mm` Dual-Axis OCCT Fit | Dome / Deck / Lid Clear | Notes |
| :--- | ---: | :---: | :---: | :---: | :---: | :--- |
| STEPPERONLINE (FLAGGED — replace for 0% China Lock #3) | `0.25 N·m` | `30.9 / 38.4 W` | `3.20× / 3.86×` | **PASS (0.000 mm³)** | `7.79 / 12.50 / 12.70 mm` | PUBLISHED |
| Miki Pulley BXW-02-10L (Japan / Plymouth MN) | `0.25 N·m` | `31.7 / 41.6 W` | `3.20× / 3.86×` | **PASS (0.000 mm³)** | `3.91 / 7.50 / 7.70 mm` | PUBLISHED (direct rear-bell mount, 0 mm adapter) |
| Miki Pulley BXW-02-10L + 5 mm Adapter (Japan / Plymouth MN) | `0.25 N·m` | `31.7 / 41.6 W` | `3.20× / 3.86×` | **FAIL (j3_enc/dome_pos_x 1.335; j2_enc/dome_neg_x 1.335 mm³)** | `0.00 / 7.50 / 7.70 mm` | PUBLISHED body + 5 mm adapter (tests Ø272 dome rear-wall interference) |
| Miki Pulley BXW-03-10 (Japan / Plymouth MN) | `0.50 N·m` | `32.9 / 46.4 W` | `6.40× / 7.71×` | **PASS (0.000 mm³)** | `3.91 / 3.00 / 3.20 mm` | PUBLISHED (+1 W/ea over 8 W B6 budget unless PWM-economized) |
| KEB Combistop 08 Size 0B (Germany / Shakopee MN) | `0.30 N·m` | `31.4 / 40.4 W` | `3.84× / 4.63×` | **PASS (0.000 mm³)** | `4.78 / 11.00 / 11.20 mm` | OD ~40.0 mm published; axial length 26 mm screening sweep (CONFIRM_DATASHEET) |
| Ogura MCNB-2G / 2GR (Japan / Somerset NJ) | `0.20 N·m` | `30.7 / 37.6 W` | `2.56× / 3.08×` | `CONFIRM_DATASHEET` | — | CONFIRM_DATASHEET (compact 8 mm D-bore; lower torque margin vs 0.25-0.30 N*m) |
| Ogura MCNB-5G / 5GR (Japan / Somerset NJ) | `0.50 N·m` | `31.8 / 41.9 W` | `6.40× / 7.71×` | `CONFIRM_DATASHEET` | — | CONFIRM_DATASHEET (compact 8 mm D-bore; top 0.50 N*m torque & 6.5-7.0 W B6 fit) |

### Live OCCT Axial-Length Sweep — `KEB Combistop 08 Size 0B` (`Ø40.0 mm`, `L = 22..32 mm`, BOTH `J2` & `J3`)

| Assumed Body Length `L` | Direct Mount (`0 mm` adp) | Direct Min Wall Clear | `+5.0 mm` Adapter | `+5.0 mm` Min Wall Clear |
| ---: | :---: | ---: | :---: | ---: |
| `22.0 mm` | **PASS** | `12.46 mm` | **PASS** | `8.22 mm` |
| `24.0 mm` | **PASS** | `10.77 mm` | **PASS** | `6.50 mm` |
| `26.0 mm` | **PASS** | `9.07 mm` | **PASS** | `4.78 mm` |
| `28.0 mm` | **PASS** | `7.36 mm` | **PASS** | `3.04 mm` |
| `30.0 mm` | **PASS** | `5.64 mm` | **PASS** | `1.30 mm` |
| `32.0 mm` | **PASS** | `3.91 mm` | **FAIL (enc clash)** | `0.00 mm` |

**Recommended Allied Brake Choice:** KEB Combistop 08 Size 0B (0.30 N*m, 6.0 W, Germany/MN; J2/J3 FoS 3.84x/4.63x @ 0.80 eff; 0.0000 mm^3 even with +5 mm adapter at L <= 30 mm [CONFIRM_DATASHEET], or L <= 35 mm direct-mount) OR Miki Pulley BXW-02-10L direct-mounted (0.25 N*m, 6.6 W, Japan/MN; 0.0000 mm^3 direct vs 1.335 mm^3 rear-encoder j2_enc/j3_enc dome clash if +5 mm adapter is added) OR Ogura MCNB-5G (0.50 N*m, 6.5-7.0 W, Japan/NJ; CONFIRM_DATASHEET).

---

## 3. Stage-2B `106/106` SO-101 Superset Rear-Sled / Compact-Front (`x_front <= +50 mm`) Stability Screening

> **Model Fidelity:** `ANALYTICAL_PRE_CAD_SCREENING (lumped-mass pre-CAD model; NOT live OCCT B-Rep solids)` (base sled `4.20 kg @ -45 mm`, rear turret `4.45 kg @ -62 mm`, optional steel ballast `1.60 kg @ -155 mm`, sled footprint `X = -185..+48 mm, Y = ±110 mm`).
- **Front Protrusion:** **`x_front = +48.0 mm <= +50.0 mm`** → clears RoboKB's closest `r_min = 52.2 mm` front prop at exact SO-101 `dx = 0 mm` by **`+4.2 mm`**!
- **`J1` Azimuth Bound:** Rear-Sled compact-front clearance (x_front <= +50 mm) applies over the forward tabletop workspace |q1| <= 90 deg; an unbounded q1 = 180 deg rotation swings the rear turret bay (X = -18..-132 mm) forward to +X = +18..+132 mm, which must be firmware-bounded inside |q1| <= 90 deg (or stationary non-rotating rear bay) for close-in RoboKB scenes.
- **Rear Bay (`X = -185..+48 mm`):** Clears up to Ø60x45 mm per motor (supports Miki BXW-02/03, KEB 08 0B, Ogura MCNB-2G/5G even with +5 mm adapters, zero Ø272 dome-wall constraint).
- **Honest Wood-Box Note:** Rear bay extends behind J1 (-185 mm), so it targets open-back tabletop SO-101 workspaces (clearing all close-in front props at exact dx=0 mm), NOT the legacy enclosed wood back wall at -18.8 mm.

| Link Class (`L1/L2`) | Counterweight Config | Mass (w/ 500 g) | Fwd `500 g` Margin (`+48 mm`) | Rear Folded `0 g` (`-185 mm`) | Lat `q1=±90°` (`±110 mm`) | 3-Axis Verdict |
| :--- | :--- | ---: | ---: | ---: | ---: | :---: |
| `HYBRID_C211_PLUS_161_182` (`161.3/182.0 mm`) | `no_ballast` | `10.66 kg` | **`+36.42 mm`** | `+117.17 mm` | `+80.69 mm` | Needs rear ballast / clamp |
| `HYBRID_C211_PLUS_161_182` (`161.3/182.0 mm`) | `with_1p6kg_rear_ballast` | `12.26 kg` | **`+58.16 mm`** | `+105.31 mm` | `+84.51 mm` | **PASS (3-axis free-standing)** |
| `C_Rev210_140_155` (`140.0/155.0 mm`) | `no_ballast` | `10.55 kg` | **`+44.29 mm`** | `+120.01 mm` | `+88.37 mm` | Needs rear ballast / clamp |
| `C_Rev210_140_155` (`140.0/155.0 mm`) | `with_1p6kg_rear_ballast` | `12.15 kg` | **`+65.19 mm`** | `+107.64 mm` | `+91.22 mm` | **PASS (3-axis free-standing)** |
| `SO101_Near_130_145` (`130.0/145.0 mm`) | `no_ballast` | `10.49 kg` | **`+47.62 mm`** | `+121.09 mm` | `+91.61 mm` | Needs rear ballast / clamp |
| `SO101_Near_130_145` (`130.0/145.0 mm`) | `with_1p6kg_rear_ballast` | `12.09 kg` | **`+68.18 mm`** | `+108.52 mm` | `+94.05 mm` | **PASS (3-axis free-standing)** |
| `SO101_Exact_116_135` (`116.0/135.0 mm`) | `no_ballast` | `10.42 kg` | **`+51.74 mm`** | `+122.28 mm` | `+95.60 mm` | **PASS (3-axis free-standing)** |
| `SO101_Exact_116_135` (`116.0/135.0 mm`) | `with_1p6kg_rear_ballast` | `12.02 kg` | **`+71.88 mm`** | `+109.46 mm` | `+97.52 mm` | **PASS (3-axis free-standing)** |

---

## 4. Complete `46/46` Modeled COTS US + Allied (`0%` China) COO Summary

- **Policy:** Amended Lock #3 (US + Allied: USA, USMCA, Japan, South Korea, EU, Taiwan; 0% China, zero REE chokepoint)
- **Scope:** Audits the committed 46-part C-Rev2.11 hardware_kit.json inventory; HYBRID_C211_PLUS swaps 3 pulley SKUs (40->54T, 24->28T, 44->40T) and 360->384-3MGT-09 within the same US+Allied families.
- **Counts:** `VERIFIED_ALLIED_FAMILY`: **`17`** · `VERIFY_FACTORY_COO_CERT`: **`27`** · `REPLACE_WITH_ALLIED_BRAKE`: **`2`** (`turret.j2_brake`, `turret.j3_brake` — STEPPERONLINE `SWB-01`).
- **Invariants:** **`7/7 PASS`** (`all_invariants_pass = True`).
