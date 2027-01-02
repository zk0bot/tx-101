# TX-101 Stage-2B Tech-Radar Study #1 & #2 — `J6` Rolling-Guide Fallback (`G13`) & `< 30 s` Tactile Wear-Sock Cartridge (`G11`)

> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **Frozen CAD Churn:** `0` lines · **Zero Fabricated Pricing / Quotes**
> **Empirical Gate Status:** `BENCH_TBD (G13 POM hysteresis, rail seal drag, G11 pad stiffness 150 N/mm & wear-sock attenuation must be measured on prototype hardware before any Stage-2B CAD cut)`
> **Machine-Readable SSOT:** [`docs/concept_c_rev211_j6_guide_and_wear_sock_study.json`](concept_c_rev211_j6_guide_and_wear_sock_study.json) · **Generator:** [`software/tx101_j6_guide_and_wear_sock_study.py`](../software/tx101_j6_guide_and_wear_sock_study.py)

---

## 1. Executive Recommendations (Zero Frozen-CAD Churn)

1. **Study #1 (`J6` Linear Guide — `G13`):** Specify PTFE-filled Delrin AF (mu~0.08, zero-CAD drop-in) through G13: strictly enforcing the S4B-2 0.16 N*m cap on the Z=28.0 mm 16T/bevel INPUT shaft delivers up to 9.01 N/jaw at pad center (eta=0.88; >>2.23 N egg & 500 g lift) while keeping pad-center hysteresis at 17.8% <= 20%.
   - **Zero-Palm-Growth Fallback (`R1`):** Option R1: Dual-offset 70 mm HIWIN MGN5H stainless rails (W=12, H=6, L=19.0 cat / 20.5 mod, L_1=13.5 mm, M_P0=2.30 N*m -> 3.07x tip FoS; THK SRS5N is lower at 1.31 N*m) at X=84..90 mm, Z=+-9.1 mm — fits outer 90x32x25 mm bounding envelope (+0.50/+0.80/+0.90 mm clear; requires internal inverted-rail & offset blade-bridge redesign), 100% 69.6 mm stroke, 0.97 N tip drag (incl. 0.50 N seal), +22 g.
   - **High-Moment Stage-2B Fallback (`R2`):** Option R2: Dual-offset 70 mm HIWIN MGN7H (W=17, H=8, L=30.8, L_1=21.8 mm, official HIWIN M_P0=4.80 N*m -> 6.41x tip FoS; THK long-block analog is SRS7N, NOT SRS7M/RSR7W; 0.80 N tip drag incl. 0.50 N seal, +41 g), requiring +5.0 mm Stage-2B palm X growth (98->103 mm).
2. **Study #2 (`< 30 s` Sacrificial Tactile Wear Skin — `G11`):** W1_silicone_50a_sock (tool-free ~15 s/pair, 8.93% load shunt <= 10% across exact 2.35 mm pad span + 13 mm closed distal toe, 0.199 N err @ 2.23 N egg, chess margin 9.30 mm; requires +0.20 mm software closed-stop offset on retrofit C-Rev2.11 blades until Stage-2B recesses pad 2.35->1.95 mm).
   - **Backup (`W2`):** W2_psa_friction_strip (0.00% parallel shunt, zero side bulk, 25 s peel-and-stick; requires +0.10 mm software closed-stop offset on retrofit blades until Stage-2B recesses pad 2.35->2.00 mm).
   - **Rejected (`W3`):** W3_rigid_tpu95a_snap_cartridge (falsified: 86.5% parallel load shunt blinds G11-FTO fragile-object sensing and violates slim chess blade envelope).

---

## 2. Study #1 — `J6` Cantilever Mechanics Mapped to `S4B-2` `0.16 N·m` Input-Shaft Cap (`Z = 28.0 mm` `16T`→`14T`)

Exact forward pinion equilibrium (`F_pinch = 10.7 N/jaw`, `20°` spur separating force, `2.45 N/jaw` vertical `500 g` shear) mapped through the `16:14` (`1.143×`) speed-up stage onto the `Z = 28.0 mm` `16T`/bevel **input shaft** where `S4B-2` enforces **`<= 0.16 N·m`** (`14T` ideal cap = `0.1400 N·m`; `0.1232 N·m` at `η = 0.88`). Rolling-guide rows include conservative **`0.50 N/carriage` (`0.35 N` `VR2`) seal/preload drag (`BENCH_TBD`)** and use true ball-track lengths (`L_1 = 13.5 / 21.8 mm`). *Model scope note: `μ_jam` is the off-center fingertip-push backdrive limit; horizontal `500 g` payload roll moment `M_y` (`0.12–0.17 N·m`) is omitted in this 1D planar screen.*

| Case | `μ` (`BENCH_TBD`) | `L_b / L_1` (`mm`) | Seal (`N`) | Drive (`N/jaw`) | Drag (`N`) | Hysteresis | `14T` τ (`N·m`) | `16T` Input τ ideal / `η=0.88` (vs `0.16`) | Max Pinch @ `0.16 N·m` (`η=0.88`) | `>20%` Hyst? |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Delrin AF PTFE (Pad Ctr, Default)** | `0.080` | `49.0` | `0.00` | `13.02` | `2.32` | `17.8%` | `0.1458` | `0.1667` (OVER) / `0.1894` (OVER) | **`9.01 N`** | `False` |
| Delrin AF PTFE (Fingertip) | `0.080` | `49.0` | `0.00` | `13.74` | `3.04` | `22.1%` | `0.1539` | `0.1759` (OVER) / `0.1999` (OVER) | **`8.53 N`** | `True` |
| POM-H Clean Dry (Pad Ctr) | `0.150` | `49.0` | `0.00` | `15.17` | `4.47` | `29.5%` | `0.1699` | `0.1942` (OVER) / `0.2207` (OVER) | **`7.68 N`** | `True` |
| POM-H Clean Dry (Fingertip) | `0.150` | `49.0` | `0.00` | `16.56` | `5.86` | `35.4%` | `0.1854` | `0.2119` (OVER) / `0.2408` (OVER) | **`7.02 N`** | `True` |
| POM-H Worn/Dusty (Pad Ctr) | `0.250` | `49.0` | `0.00` | `18.45` | `7.75` | `42.0%` | `0.2067` | `0.2362` (OVER) / `0.2684` (OVER) | **`6.22 N`** | `True` |
| POM-H Worn/Dusty (Fingertip) | `0.250` | `49.0` | `0.00` | `20.85` | `10.15` | `48.7%` | `0.2336` | `0.2669` (OVER) / `0.3033` (OVER) | **`5.48 N`** | `True` |
| POM-H Contaminated (Fingertip) | `0.350` | `49.0` | `0.00` | `25.51` | `14.81` | `58.0%` | `0.2857` | `0.3265` (OVER) / `0.3710` (OVER) | **`4.37 N`** | `True` |
| **`R1`: HIWIN `MGN5H` (Tip + Seal)** | `0.004` | `13.5` | `0.50` | `11.67` | `0.97` | `8.3%` | `0.1307` | `0.1494` (OK) / `0.1698` (OVER) | **`10.06 N`** | `False` |
| **`R2`: HIWIN `MGN7H` (Ctr + Seal)** | `0.004` | `21.8` | `0.50` | `11.42` | `0.72` | `6.3%` | `0.1279` | `0.1462` (OK) / `0.1661` (OVER) | **`10.29 N`** | `False` |
| **`R2`: HIWIN `MGN7H` (Tip + Seal)** | `0.004` | `21.8` | `0.50` | `11.50` | `0.80` | `7.0%` | `0.1288` | `0.1472` (OK) / `0.1673` (OVER) | **`10.21 N`** | `False` |
| Cross-Roller `VR2` (Tip + Seal) | `0.003` | `20.0` | `0.35` | `11.29` | `0.59` | `5.3%` | `0.1265` | `0.1446` (OK) / `0.1643` (OVER) | **`10.41 N`** | `False` |

### 3D `X × Y × Z` Packaging Audit Inside `90 × 32 × 25 mm` Split Palm & Coupled `65 °C` Arm Torques

- **Naive Single-Rail Dual-Carriage (Falsified):** `2×` carriages on one `84 mm` rail yield only **`22.4 mm`** (`MGN7H`) or **`39.0 mm`** (`MGN7C`) total stroke (`<< 69.6 mm`).
- **Option `R1` — Dual-Offset `70 mm` HIWIN `MGN5H` (Zero Outer-Palm Growth; Internal Bridge Redesign Required):** `W = 12.0 mm` (Z) × `H = 6.0 mm` (X) × `L = 19.0 mm` catalog (`20.5 mm` conservative, `L_1 = 13.5 mm`) at `X = 84.0..90.0 mm`, `Z = ±9.1 mm` (`Z = ±[3.1, 15.1] mm`) fits inside the unmodified outer `90×32×25 mm` bounding envelope (`+0.50 mm` to `14T` pinion, `8.0 mm` front cover intact, `+0.80 mm` POM web to `R = 2.30 mm` front bore / `+1.10 mm` to `Ø4` shaft, `+0.90 mm` inside `32 mm` palm, `+1.05 mm` to `j6_motor_sleeve`), preserves **`100%` `69.6 mm` stroke** (`49.5 mm >= 34.5 mm/jaw`), achieves **`4.30×`** pad-center / **`3.07×`** tip static moment FoS (official HIWIN `MGN5H` `M_P0 = 2.30 N·m`; `THK SRS5N` is lower at `1.31 N·m → 1.75×`), and adds only **`+22 g`** (`J2 83.6%`, `J3 67.4%`, `J4 79.7%`). *Internal CAD note: Fits outer 90x32x25 mm bounding envelope only (NOT a zero-redesign internal swap): requires inverting rail into grip_body_front at X=90 mm, routing an offset carriage-to-blade bridge in the 3.5 mm Z bands (+-[3.1, 6.6] or +-[11.6, 15.1]) around the 5 mm rail, M2 fastener depth clearance, and asymmetric outer-end blade mount (~2.8 mm from carriage end).*
- **Option `R2` — Dual-Offset `70 mm` HIWIN `MGN7H` (Stage-2B Expanded Palm, Higher Moment Margin):** Does **NOT** fit unmodified `90×32×25 mm` palm (`Z-mount needs 2x17.0=34.0 mm > 32.0 mm palm height (clashes j6_motor_sleeve & 14T pinion); 90-deg X-mount reaches X=101.0 mm > 98.0 mm front face.`). Requires **`+5.0 mm X depth (X=98.0 -> 103.0 mm) to house 90-deg rotated MGN7H (H=8.0 in Z, W=17.0 in X) with 2.0 mm front cover.`**, delivering official HIWIN `M_P0 = 4.80 N·m` (**`8.97×`** pad-center / **`6.41×`** tip FoS; THK long-block analog is `SRS7N`, NOT standard `SRS7M` or `15 mm` wide `RSR7W`) at **`+41 g`** (`J2 84.7%`, `J3 68.5%`, `J4 81.1%`).

---

## 3. Study #2 — `< 30 s` Quick-Swap Sacrificial Tactile Wear Skins Over `G11-FTO` (`40 × 13 × 2.35 mm`)

Computed across the **exact `2.35 mm` pad shear span** (`2 × 40.0 + 13.0 = 93.0 mm` perimeter including the closed distal fingertip toe on `W1`/`W3`; screening `k_pad = 150 N/mm` is **`BENCH_TBD`**). **Retrofit Closed-Gap Warning:** Unmodified `C-Rev2.11` closed gap is `0.60 mm`, so `W1` (`2 × 0.40 = 0.80 mm`) and `W2` (`2 × 0.35 = 0.70 mm`) pre-touch by **`-0.20 mm` / `-0.10 mm`** at `q_j6 = 0` and require a matching software closed-stop offset until Stage-2B recesses the base pad (`2.35 → 1.95 / 2.00 mm`).

| Option | Face / Side (`mm`) | `E` (`MPa`) | `k_shunt` (`N/mm`) | Force Shunt | Egg Err @ `2.23 N` | Swap / Pair | Jaw `Y × Z` (`mm`) | Chess Margin (`mm`) | Retrofit Raw Gap (`mm`) | Stage-2B Pad (`mm`) | Verdict |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `W1_silicone_50a_sock` | `0.40 / 0.50` | `2.2` | `14.71` | `8.93%` | `0.199 N` | `15 s` | `7.25 × 15.00` | `9.30` | `-0.20..68.80` *(SW stop req)* | `1.95` | **RECOMMENDED** |
| `W2_psa_friction_strip` | `0.35 / 0.00` | `3.0` | `0.00` | `0.00%` | `0.000 N` | `25 s` | `6.70 × 14.00` | `10.40` | `-0.10..68.90` *(SW stop req)* | `2.00` | **BACKUP (0% Shunt)** |
| `W3_rigid_tpu95a_snap_cartridge` | `1.00 / 1.20` | `60.0` | `962.62` | `86.52%` | `1.929 N` | `12 s` | `8.55 × 16.40` | `6.70` | `-1.40..67.60` *(SW stop req)* | `1.35` | **REJECTED** |

### Mandatory `G11` Bench Verification Before Shipping Wear Socks (`BENCH_TBD`)
1. Verify `<= 10%` strain-gauge sensitivity attenuation and `<= 0.15 N` zero-tare drift across `5` consecutive tool-free sock swaps on dead-weight fixtures (`tools/tactile-cal/index.html`).
2. Enforce software closed-stop offset (`+0.20 mm` for `W1` / `+0.10 mm` for `W2`) on retrofit `C-Rev2.11` blades so opposing skins do not pre-compress at `q_j6 = 0`; recess Stage-2B base pad thickness (`2.35 → 1.95 mm`) to restore exact `0.60..69.60 mm` hardware stop.
3. Confirm dry friction `μ >= 1.1` and fragile raw-egg soft-close `<= 2.5 N/jaw` without slip or shell crack.

---

## 4. Deterministic Verification Summary (`9/9 PASS`)

- `single_rail_dual_carriage_falsified_for_69p6mm_stroke`: **PASS**
- `unexpanded_mgn7h_honestly_falsified_in_32mm_palm`: **PASS**
- `dual_offset_mgn5h_fits_unmodified_3d_palm_with_3x_tip_fos`: **PASS**
- `dual_offset_mgn7h_expanded_palm_hits_6p41x_official_fos_and_hot_caps`: **PASS**
- `s4b2_0p16nm_mapped_to_16t_input_shaft_correctly`: **PASS**
- `rolling_guides_with_seal_drag_cut_tip_drag_over_90pct_vs_worn_pom`: **PASS**
- `w1_silicone_sock_passes_exact_2p35mm_plus_toe_shunt_floor_and_flags_pretouch`: **PASS**
- `w2_psa_strip_has_exact_zero_shunt_and_passes`: **PASS**
- `w3_rigid_cartridge_falsified_by_shunt_and_envelope`: **PASS**
