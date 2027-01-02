# TX-101 Stage-2B Perfection v3 — `U_STRADDLE_VERT_Z216_P64` Live 3D OpenCASCADE & MuJoCo `4.2.0` Proof

> **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · Frozen Round-11 R2 `cad/tx101_concept_c_rev2_dome_study.py` **UNTOUCHED (`0` lines changed)** · Stage-1 Founder `HOLD` (`$0` spend) · Zero fabricated distributor quotes.

---

## 1. Live 3D OpenCASCADE B-Rep Verification (`U_STRADDLE_VERT_Z216_P64`, `OPT_140_155`)

- **Single-Manifold Assembly:** **`83/83`** single-manifold OCCT solids (`12.8015 kg` w/ single `258×380×6.35 mm` A36 steel sled = **`4.8870 kg`**, **`0 kg` extra ballast**).
- **Zero-Collision Verification:** **`0.0000 mm³`** across **`3,403`** zero-pose pairs, **`24,255`** 9-pose extreme ROM pairs (incl. live `wall_left`), ALL **`9/9`** ISO 13050 belt corners (`3× b2 + 3× b3 + 3× el`), AND ALL **`6/6`** dual-axis (`j2` + `j3`) Allied brake envelopes (`Miki BXW-02-10L`, `KEB Combistop 08 0B`, `Ogura MCNB-5G`, direct & `+5 mm` adapter — generous open rear-bay clearance avoiding the old `Ø272` dome `+5 mm` clash!).
- **Exact `wall_left` & Close-In Prop Clearances (`dx = 0 mm`):** Front D-nose (`r = 39.5, x_min = -12.5`) clears `wall_left` by **`+1.300 mm`** and `ep411` (`r = 42.815 mm`) by **`+3.315 mm`**; over-wall bridge (`Z = 76..86 mm`, FoS = **`97.2×`**, `δ = 0.2 µm` @ `100 N + 6 N·m`) clears `wall_left` by **`+16.000 mm`**; rear A36 sled clears `wall_left` by **`+1.200 mm`**; compact `m=1.0` `66T` `J1` bull gear clears `wall_left` by **`+5.000 mm`**.
- **`VERT_Z216` Vertical Motor Stack:** `M_j2 = (-95.0, 121.31)` & `M_j3 = (-129.59, 181.39)` → **`c–c = 69.33 mm`** (`+15.33 mm` between `Ø54` cans), `87.0 mm` side-rails, Allied **KEB Combistop 08 0B** (`0.30 N·m`, DE/MN; ZERO `STEPPERONLINE SWB-01`).
- **Compact `64×24 mm` Palm + Unified `B1-ConcaveV` (`301SS` + Smooth-On `Dragon Skin 10 NV`):** Closed blade+pad pair width = **`7.100 mm`** (`< 8.000 mm` clip slot → **`+0.450 mm/side`** clearance), `g=0` opposing pad gap = **`+0.3625 mm`** (`0.0000 mm³` self-penetration). *Unified B1-ConcaveV (301SS 7.100 mm closed + US Smooth-On Dragon Skin 10 NV opposing concave V-groove euler_z=+-0.45 rad, 5.888 mm floor, +0.3625 mm g=0 gap, 0 self-penetration, tipClip=-1.43 mm transient compliance) is tracked strictly separately from stock Track A G11-FTO; B1-Louver (19/23 blind) is retained strictly as regression baseline; friction & abrasion remain BENCH_TBD.*

---

## 2. True 2D Anti-Tip (Exact OCCT CoM, `0 kg` Extra Ballast) & Live MuJoCo `4.2.0` Physics

- **Exact OCCT True 2D Anti-Tip (`X ∈ [-405.0, +39.5]`, `Y ∈ ±129.0 mm`):** Forward outstretched `500 g` margin = **`+125.63 mm`**, rear folded `0 g` = **`+270.90 mm`**, lateral `q1 = ±90°` `500 g` = **`+126.47 mm`** (`all_3_axes_ge_50mm_zero_ballast = True`).
- **Live MuJoCo `4.2.0` (`mjEQ_WELD = 0`, `65 °C` hot caps):** `J2` **`61.4%`** (`2.522 N·m`), `J3` **`59.7%`** (`2.372 N·m`), `J4` `70.7%`, `3MGT` working FoS **`2.18× / 2.36× / 2.29×`** (`min 2.18×`), `H3` unreduced **`270.63 N <= 280 N`**, `J1 1.0 s` slew **`2.196 N·m`** (`<= 2.57 N·m` hot cap: **`True`**), **Wegiel-30 Chess (`x_front = +39.5 mm`, `a8 = 320.68 mm`) = `64/64` grasp & `64/64` transit PASS**, **`3/3`** zero-weld rollout (`cube 0.12 mm`, `pin 1.47 mm`, `500 g 95.47 mm`, `0` hits).
- **Allied Holding Brakes (`0.80` eff):** `Miki BXW-02-10L` (`0.25 N·m`, JP/MN) = **`3.81× / 4.12×`**, `KEB Combistop 08 0B` (`0.30 N·m`, DE/MN) = **`4.57× / 4.94×`**, `Ogura MCNB-5G` (`0.50 N·m`, JP/NJ) = **`7.61× / 8.24×`**.

| Belt Stage | Teeth | Stock Gates GT3 | Open Pitch | Nom Slack | ISO 13050 Short+CD | Pinion TIM | Wrap |
| :--- | :---: | :--- | ---: | ---: | ---: | ---: | ---: |
| `b2_399_3mgt_09` | `20T/64T` | `399-3MGT-09` | `397.566 mm` | `+1.434 mm` | `+0.836 mm` | `9.46T` | `17.15°` |
| `b3_375_3mgt_09` | `20T/48T` | `375-3MGT-09` | `371.602 mm` | `+3.398 mm` | `+2.798 mm` | `10.10T` | `26.29°` |
| `el_381_3mgt_15` | `28T/38T` | `381-3MGT-15` | `379.163 mm` | `+1.837 mm` | `+1.237 mm` | `14.25T` | `19.70°` |

---

## 3. US + Allied (`0%` China) BOM & Distributor Stock Watch (`QUOTE_TBD`, Zero Fabricated Pricing)

| Item | US + Allied Sourcing & Stock Watch | Gate |
| :--- | :--- | :--- |
| Allied J2/J3 Brakes (replaces STEPPERONLINE SWB-01) | Miki Pulley BXW-02-10L (JP/MN) / KEB Combistop 08 0B (DE/MN) / Ogura MCNB-5G (JP/NJ) | `G2 / COO_CERT_OPEN / QUOTE_TBD` |
| Gates GT3 375-3MGT-09 (J3 base 20T/48T) | Verify US distributor stock (Motion / RS / MRO / Royal) before G6 freeze | `G6 / STOCK_VERIFY / QUOTE_TBD` |
| Gates GT3 381-3MGT-15 (J3 elbow 28T/38T) | Verify US SKU availability (127T 15 mm) | `G6 / STOCK_VERIFY / QUOTE_TBD` |
| Gates GT3 399-3MGT-09 (J2 base 20T/64T) | Verify US SKU availability (133T 9 mm) | `G6 / STOCK_VERIFY / QUOTE_TBD` |
| Single 6.35 mm A36 Steel Rear Sled (258x380 mm = 4.887 kg) & Z=76..86 Bridge | Domestic US laser/waterjet A36 steel (0 kg extra ballast) + 6061-T6 CNC bridge | `G6 / QUOTE_TBD` |
| Compact 64x24 mm Delrin AF Split Palm & B1-ConcaveV 7.100 mm 301SS + Smooth-On Dragon Skin 10 NV Tips | Domestic US CNC Delrin AF + 301SS + Smooth-On US silicone (0.450 mm/side clip-slot tol; tipClip=-1.43 mm transient compliance; friction BENCH_TBD; B1-Louver kept as regression baseline) | `G6 / G11 / G13 / BENCH_TBD` |

- **Invariants:** **`9/9 PASS`** (`all_invariants_pass = True`).
