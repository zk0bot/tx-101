# TX-101 Stage-2B Tech-Radar Study #1 & #2 — `J6` `MGN7H` Guide Fallback (`G13`) & `< 30 s` Tactile Wear-Sock Cartridge (`G11`)

> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **Frozen CAD Churn:** `0` lines · **Zero Fabricated Pricing / Quotes**
> **Empirical Gate Status:** `BENCH_TBD (G13 POM hysteresis & G11 wear-sock attenuation must be measured on prototype hardware before any Stage-2B CAD cut)`
> **Machine-Readable SSOT:** [`docs/concept_c_rev211_j6_guide_and_wear_sock_study.json`](concept_c_rev211_j6_guide_and_wear_sock_study.json) · **Generator:** [`software/tx101_j6_guide_and_wear_sock_study.py`](../software/tx101_j6_guide_and_wear_sock_study.py)

---

## 1. Executive Recommendations (Zero Frozen-CAD Churn)

1. **Study #1 (`J6` Linear Guide Fallback — `G13`):** **Specify PTFE-filled Delrin AF (`μ ≈ 0.08`, zero-CAD-change drop-in keeping `10.7 N` pad-center torque at `0.1458 <= 0.16 N·m` `S4B-2` cap)** for `G6`/`G13` bench bring-up, and pre-register a deterministic escalation trigger (**measured hysteresis `> 20%`** or **breakaway stiction `> 1.5 N/jaw`**). If triggered, adopt **Dual-Offset `70 mm` `MGN7H`-class stainless rails (`Z = ±9.1 mm`, `1` carriage/rail, `L_c = 30.8 mm`, allied/Japan/Taiwan non-China COO)**: a naive single `84 mm` rail with two carriages collapses jaw stroke to `22.4 mm` (`MGN7H`) / `39.0 mm` (`MGN7C`), whereas dual-offset rails preserve **`100%` of the `0.60..69.60 mm` stroke**, slash `10.7 N` fingertip drag from **`10.15–14.81 N` (worn/contaminated POM) down to `0.22 N` (`97.8%` cut vs worn POM)**, achieve **`9.48×`** static moment FoS, and add only **`+41 g`** net wrist mass (keeping `J2 84.7%`, `J3 68.5%`, `J4 81.1%` strictly below `65 °C` continuous caps).
2. **Study #2 (`< 30 s` Sacrificial Tactile Wear Skin — `G11`):** Adopt **Option `W1` (Tool-Free Stretch-Fit Shore 50A Silicone Wear Sock, `0.40 mm` face / `0.50 mm` side web, locking behind the `X = 108.7 mm` blade shear shoulder)** as primary (`~15 s/pair` tool-free swap, only **`4.72%`** parallel force shunt vs `10%` floor, **`0.105 N`** error at `2.23 N` egg grasp) and **Option `W2` (`0.35 mm` PSA friction strip, `0.00%` shunt)** as zero-bulk chess backup. **Reject rigid Shore 95A TPU/PETG snap-clips (`W3`)**: `76.4%` parallel load shunting blinds `G11-FTO` fragile-object sensing and breaks the slim `4.0 × 14.0 mm` chess blade envelope.

---

## 2. Study #1 — `J6` Cantilever Drawer-Bind Mechanics (`L_rack = 49.0 mm`, `F_pinch = 10.7 N/jaw`, `m = 0.8` `14T` Pinion)

Exact coupled rigid-body equilibrium including both `2·F_pinch·(L_arm/L_rack)` end-couple normal reactions, `F_drive·tan(20°)` spur tooth separating force, and `2.45 N/jaw` (`500 g`) vertical payload shear (`L_arm = 50.0 mm` at pad center `X = 130.5 mm`, `70.0 mm` at fingertip `X = 150.5 mm`):

| Case | `μ` (`BENCH_TBD`) | `L_arm` (`mm`) | Moment (`N·m`) | Drawer-Bind `μ_jam` | Drive Force (`N/jaw`) | Friction Drag (`N`) | Hysteresis Loss | `14T` Pair Torque (`N·m` vs `0.16` `S4B-2` Cap) | `G13` Escalate? |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Delrin AF PTFE-Filled (Pad Ctr, Zero-CAD Drop-In)** | `0.080` | `50.0` | `0.535` | `0.490` | `13.02` | `2.32` | `17.8%` | `0.1458` (OK) | `True` |
| Delrin AF PTFE-Filled (Fingertip) | `0.080` | `70.0` | `0.749` | `0.350` | `13.74` | `3.04` | `22.1%` | `0.1539` (OK) | `True` |
| POM-H Clean Dry (Pad Ctr) | `0.150` | `50.0` | `0.535` | `0.490` | `15.17` | `4.47` | `29.5%` | `0.1699` (**EXCEEDS**) | `True` |
| POM-H Clean Dry (Fingertip) | `0.150` | `70.0` | `0.749` | `0.350` | `16.56` | `5.86` | `35.4%` | `0.1854` (**EXCEEDS**) | `True` |
| POM-H Worn/Dusty (Pad Ctr) | `0.250` | `50.0` | `0.535` | `0.490` | `18.45` | `7.75` | `42.0%` | `0.2067` (**EXCEEDS**) | `True` |
| POM-H Worn/Dusty (Fingertip) | `0.250` | `70.0` | `0.749` | `0.350` | `20.85` | `10.15` | `48.7%` | `0.2336` (**EXCEEDS**) | `True` |
| POM-H Contaminated (Fingertip) | `0.350` | `70.0` | `0.749` | `0.350` | `25.51` | `14.81` | `58.0%` | `0.2857` (**EXCEEDS**) | `True` |
| **Dual-Offset `MGN7H` (`L_c=30.8`, Pad Ctr)** | `0.004` | `50.0` | `0.535` | `0.308` | `10.87` | `0.17` | `1.5%` | `0.1217` (OK) | `False` |
| **Dual-Offset `MGN7H` (`L_c=30.8`, Fingertip)** | `0.004` | `70.0` | `0.749` | `0.220` | `10.92` | `0.22` | `2.0%` | `0.1223` (OK) | `False` |
| Cross-Roller `VR2` (`L_c=30.0`, Fingertip) | `0.003` | `70.0` | `0.749` | `0.214` | `10.87` | `0.17` | `1.6%` | `0.1217` (OK) | `False` |

### Packaging, Stroke & Coupled `65 °C` Arm-Torque Impact (`MGN7H` Fallback)

- **Why Naive Single-Rail Fails:** Putting `2×` carriages on one `84 mm` rail inside the `90 mm` palm yields only **`22.4 mm`** (`MGN7H`) or **`39.0 mm`** (`MGN7C`) total stroke — failing our `69.6 mm` jaw specification.
- **Why Dual-Offset `70 mm` Rails (`Z = ±9.1 mm`, `1` Carriage/Rail) Succeed:** Each `MGN7H` carriage (`30.8 mm`) gains **`39.2 mm`** travel (`>= 34.50 mm` required per jaw), preserving **`69.6 mm`** clear stroke inside the exact `90 mm` palm with **`9.48×`** static pitch-moment FoS (`7.1 / 0.749 N·m`).
- **Cross-Roller (`VR2`-class) Trade-Off:** Slightly lower rolling friction (`μ ≈ 0.003` vs `0.004`), but cage-stroke ratio (`0.5–0.6×`) requires longer ways, `±0.01 mm` ground steel preload shoulders, and anti-creep geared cages (`VR2-G`) to survive vertical `J5` roll rotations — making bolt-on **`MGN7H`** strictly simpler and more serviceable.
- **Net Mass Impact (`+41.0 g` at palm CG):** Projected `500 g` outstretched torques remain inside all `65 °C` hot continuous caps: `J2 = 3.915 / 4.62 N·m (84.7%)`, `J3 = 3.061 / 4.47 N·m (68.5%)`, `J4 = 0.916 / 1.13 N·m (81.1%)`.

---

## 3. Study #2 — `< 30 s` Quick-Swap Sacrificial Tactile Wear Skins Over `G11-FTO` (`40 × 13 × 2.35 mm`)

Any wraparound wear sock forms a parallel elastic path (`k_shunt`) bridging the tactile pad to the rigid `6061` blade (`k_pad ≈ 150 N/mm` flexure stiffness screening). Parallel shunting MUST stay **`<= 10%`** to preserve `<= 2.5 N/jaw` fragile raw-egg sensitivity:

| Option | Face / Side Wall (`mm`) | `E` (`MPa`) | `k_shunt` (`N/mm`) | Force Shunt Attenuation | Error @ `2.23 N` Egg | Swap Time / Pair | Jaw Section `Y × Z` (`mm`) | Retrofit Clear Stroke (`mm`) | Stage-2B Pad Thk (`mm`) | Verdict |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `W1_silicone_50a_sock` | `0.40 / 0.50` | `2.2` | `7.43` | `4.72%` | `0.105 N` | `15 s` (None (tool-free slip-on)) | `7.25 × 15.00` | `0.00..68.80` | `1.95` | **RECOMMENDED** |
| `W2_psa_friction_strip` | `0.35 / 0.00` | `3.0` | `0.00` | `0.00%` | `0.000 N` | `25 s` (IPA wipe + peel-and-stick) | `6.70 × 14.00` | `0.00..68.90` | `2.00` | **BACKUP (0% Shunt)** |
| `W3_rigid_tpu95a_snap_cartridge` | `1.00 / 1.20` | `60.0` | `486.49` | `76.43%` | `1.704 N` | `12 s` (None (snap-clip)) | `8.55 × 16.40` | `0.00..67.60` | `1.35` | **REJECTED** |

### Mandatory `G11` Bench Verification Before Shipping Wear Socks (`BENCH_TBD`)
1. Verify `<= 10%` strain-gauge sensitivity attenuation and `<= 0.15 N` zero-tare drift across `5` consecutive tool-free sock swaps on dead-weight fixtures (`tools/tactile-cal/index.html`).
2. Confirm dry friction `μ >= 1.1` (matching MuJoCo `μ = 1.2` screening) and fragile raw-egg soft-close `<= 2.5 N/jaw` without slip or shell crack.
3. For Stage-2B pad molding, recess the base `G11-FTO` elastomer thickness from `2.35 → 1.95 mm` so a `0.40 mm` Shore 50A silicone sock restores the exact `0.60..69.60 mm` B-Rep clear stroke.

---

## 4. Deterministic Verification Summary (`9/9 PASS`)

- `single_rail_dual_carriage_falsified_for_69p6mm_stroke`: **PASS**
- `dual_offset_mgn7h_preserves_full_stroke_and_hot_caps`: **PASS**
- `mgn7h_cuts_tip_drag_over_95pct_vs_worn_pom`: **PASS**
- `delrin_af_pad_ctr_stays_within_s4b2_0p16nm_cap`: **PASS**
- `contaminated_pom_exceeds_s4b2_0p16nm_cap_triggering_g13_escalation`: **PASS**
- `w1_silicone_sock_passes_shunt_swap_and_chess_envelope`: **PASS**
- `w2_psa_strip_has_exact_zero_shunt_and_passes`: **PASS**
- `w3_rigid_cartridge_falsified_by_shunt_and_envelope`: **PASS**
- `honesty_and_zero_cad_churn_intact`: **PASS**
