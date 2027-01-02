# TX-101 Stage-2B Perfection v3 — `U_STRADDLE_VERT_Z216_P64` + `B1-ConcaveV` Live 3D OpenCASCADE & MuJoCo `4.2.0` Proof

> **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · Frozen Round-11 R2 `cad/tx101_concept_c_rev2_dome_study.py` **UNTOUCHED (`0` lines changed)** · Stage-1 Founder `HOLD` (`$0` spend) · Zero fabricated distributor quotes.

---

## 1. Live 3D OpenCASCADE B-Rep Verification (`U_STRADDLE_VERT_Z216_P64`, `OPT_140_155`)

- **Single-Manifold & Load-Path Connected Assembly:** **`90/90`** single-manifold OCCT solids (`13.3786 kg` modeled B-Rep w/ single **`258(X)×380(Y)×6.35 mm`** A36 steel sled `X ∈ [-360, -102], Y ∈ ±190 mm` = **`4.8870 kg`**, **`0 kg` extra ballast**; `+1.9494 kg` allowance for fasteners/harness/PCB/shrouds to `15.328 kg` Lane D reference); **100% load-path connected** (`max_nearest_neighbor = 0.800 mm <= 1.50 mm`, `0` floating parts — includes bolted `j1_bearing_tower`, conjugate `45°` miter bevels, `J1` `363-3MGT-09` over-wall belt + idler, `brg_upper_retainer_cap` + spindle thrust shoulder, twin `turret_yoke_pos/neg` supporting PLG52 flanges / guards / idlers / `j2_axle`, exact `Ø20.0 mm` `6804-2RS` coaxial fit, and flush `P64` palm + J6 transfer gear train!).
- **Zero-Collision Verification (Including BOTH `wall_left` AND `eye/spec/*` Walls):** **`0.0000 mm³`** across **`4,005`** zero-pose pairs (`g=15 mm`), closed-jaw (`g=0 mm`), max-open (`g=22 mm = 44 mm`), **`28,485`** 9-pose extreme ROM pairs (incl. BOTH live `wall_left` `[-23.8,-13.8]` AND `eye/spec/*` `[-98.8,-88.8]` walls!), ALL **`9/9`** ISO 13050 belt corners (`3× b2 + 3× b3 + 3× el`), AND ALL **`8/8`** true-catalog dual-axis (`j2` + `j3`) Allied brake envelopes (`Miki BXW-02-10L Ø47×32/37`, `Miki BXW-03-10 Ø56×32/37`, `KEB Combistop 08 0B Ø40×26/31`, `Ogura MCNB-5G Ø45×25/30`, direct & `+5 mm` adapter!).
- **Exact `wall_left`, `eye/spec/*`, `ep411`, Bridge & `J1` Over-Wall Belt Checks (`dx = 0 mm`):** Front D-nose (`r = 39.5, x_min = -12.5, Z < 76 mm`) clears `wall_left` by **`+1.300 mm`** and stationary `ep411` (`r = 42.815 mm, Z < 76 mm`) by **`+3.315 mm`** across all `q1` *(above `Z = 76 mm`, rotating rear motor bay reaches `162.59 mm` at `q1 = 180°`)*. Rear `258(X)×380(Y)` A36 sled clears ALL `18/18` `eye/spec/*` walls by **`+3.200 mm`** (`j1_bearing_tower` clears by `+3.400 mm`). Over-wall bridge (`Z = 76..86 mm`, `89.7 mm` clear tunnel span) clears BOTH walls by **`+16.000 mm`** with governing bore net-section FoS = **`8.5×`** (`b_net = 28.2 mm`, `K_t = 1.8`, `δ = 8.07 µm` @ `100 N + 6 N·m`). Horizontal `J1` `18T/66T` `363-3MGT-09` belt (`Z = 65..74 mm`) clears BOTH walls by **`+5.000 mm`** (`FoS = 2.62×`).
- **`VERT_Z216` Vertical Motor Stack:** `M_j2 = (-95.0, 121.3058)` (`R = 134.1343 mm`) & `M_j3 = (-129.5918, 181.3883)` (`R = 134.1343 mm`) → **`c–c = 69.33 mm`** (`+15.33 mm` between `Ø54` cans; live 3D belt-to-opposite-motor clear **`41.01 / 39.32 mm`**), `87.0 mm` side-rails, Allied **KEB Combistop 08 0B** (`0.30 N·m`, DE/MN; ZERO `STEPPERONLINE SWB-01`).
- **Flush `64×24 mm` Palm + Full-Length `B1-ConcaveV` (`301SS` + Smooth-On `Dragon Skin 10 NV`):** Closed blade+pad pair width = **`7.100 mm`** (`< 8.000 mm` clip slot → **`+0.450 mm/side`** clearance), `g=0` opposing pad gap = **`+0.3625 mm`** (`0.0000 mm³` self-penetration, full-length `±0.45 rad` concave V-groove depth `0.3978 mm`). *Unified B1-ConcaveV (301SS 7.100 mm closed + US Smooth-On Dragon Skin 10 NV full-length symmetric +-0.45 rad concave V-pocket anchored to 5.888 mm floor ratio, +0.3625 mm g=0 gap, 0 self-penetration) is tracked strictly separately from stock Track A G11-FTO; B1-Louver (19/23 blind) is retained strictly as regression baseline; upstream Lane D/E 2 kHz receipts noted tipClip=-1.43 mm transient compliance; friction & abrasion remain BENCH_TBD.*

---

## 2. Exact `360°` 2D Convex-Hull Anti-Tip (`0 kg` Ballast), E-Stop Slam & Live MuJoCo `4.2.0` (`PAD_OFFSET_X = 119.5 mm`)

- **Exact `360°` 2D Convex-Hull Anti-Tip (`72` azimuths × `4` load cases, `0 kg` extra ballast):** Outstretched `500 g` (`q1=0°` **`+115.59 mm`**, `360°` min **`+108.08 mm`** @ `q1=220°`), folded back `0 g` (`q1=0°` **`+150.89 mm`**, `360°` min **`+69.02 mm`** @ `q1=220°`), governing `360°` worst-case (`folded_back_500g` @ `q1=220°`) = **`+56.34 mm >= 50.0 mm`** (`PASS`).
- **Live MuJoCo `4.2.0` (True `PAD_OFFSET_X = 119.5 mm`, `full_reach = 414.5 mm`, `mjEQ_WELD = 0`, `65 °C` hot caps):** `J2` **`60.0%`** (`2.463 N·m` / `4.1067 N·m`), `J3` **`57.1%`** (`2.268 N·m` / `3.971 N·m`), `J4` `64.7%` modeled (**`70.5%`** w/ full `0.3772 kg` hardware wrist, `< 85%` PASS), `3MGT` working FoS **`2.23× / 2.47× / 2.40×`** (`min 2.23×`), `H3` unreduced **`268.60 N <= 280 N`**, `J1 1.0 s` slew **`2.163 N·m`** (`<= 2.57 N·m` hot cap: **`True`**).
- **Open-Bay Thermal Screening (Uncorrupted Anchor, No Dome):** Non-brake motor+driver = **`23.3 W`** → w/ `KEB 08 0B` = **`26.3 W`** (`12 V PWM`) / **`35.3 W`** (`24 V full`), w/ `Miki BXW-02-10L` = **`26.5 W`** (`12 V PWM`) / **`36.1 W`** (`24 V full`), w/ `Ogura MCNB-5G` = **`41.3 W`** (`24 V full`).
- **Wegiel-30 Chess (True `119.5 mm` Pad Center, Exact `pad_tcp` Site):** Recommended standoff `x_near = 60.0 mm` (`a8 = 332.04 mm`) = **`64/64` grasp & `64/64` transit PASS** *(disclosed tight `x_near = 48.0 mm`: `64/64` grasp & `62/64` transit)*. Shared-kinematics 3-task zero-weld smoke test: **`3/3 PASS`** (`cube 3.66 mm`, `pin 1.03 mm`, `500 g 89.82 mm`, `0` hits; full `106/106` `wall_left` + `B1-ConcaveV` `2 kHz` verification is logged separately in independent Lane D/E blind receipts).
- **Allied Holding Brakes (`0.80` Static Hold + Dynamic E-Stop Slam Tipping FoS):** `Miki BXW-02-10L` (`0.25 N·m`, JP/MN) = static **`3.90×/4.31×`**, slam fwd/360° **`1.31×/0.62×`**; `KEB Combistop 08 0B` (`0.30 N·m`, DE/MN) = static **`4.68×/5.17×`**, slam fwd/360° **`1.09×/0.51×`**; `Ogura MCNB-5G` / `BXW-03-10` (`0.50 N·m`) = static **`7.80×/8.62×`**, slam fwd/360° **`0.66×/0.31×`** (**`< 1.0×` → MANDATORY DRV8873H active decel before brake engagement!**).

| Belt Stage | Teeth | Stock Gates GT3 | Open Pitch | Nom Slack | ISO 13050 Short+CD | Pinion TIM | Pinion Wrap | Idler Wrap |
| :--- | :---: | :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `j1_363_3mgt_09` | `18T/66T` | `363-3MGT-09` | `360.583 mm` | `+2.417 mm` | `+1.819 mm` | `8.41T` | `168.10°` | `24.55°` |
| `b2_399_3mgt_09` | `20T/64T` | `399-3MGT-09` | `397.566 mm` | `+1.434 mm` | `+0.836 mm` | `9.46T` | `170.35°` | `17.15°` |
| `b3_375_3mgt_09` | `20T/48T` | `375-3MGT-09` | `371.602 mm` | `+3.398 mm` | `+2.798 mm` | `10.10T` | `181.80°` | `26.29°` |
| `el_381_3mgt_15` | `28T/38T` | `381-3MGT-15` | `379.163 mm` | `+1.837 mm` | `+1.237 mm` | `14.25T` | `183.18°` | `19.70°` |

---

## 3. US + Allied (`0%` China) BOM & Distributor Stock Watch (`QUOTE_TBD`, Zero Fabricated Pricing)

| Item | US + Allied Sourcing & Stock Watch | Gate |
| :--- | :--- | :--- |
| Allied J2/J3 Brakes (replaces STEPPERONLINE SWB-01) | Miki Pulley BXW-02-10L (Ø47x32/37, JP/MN) / KEB Combistop 08 0B (Ø40x26/31, DE/MN) / Ogura MCNB-5G (Ø45x25/30, JP/NJ) / BXW-03-10 (Ø56x32/37, JP/MN) | `G2 / COO_CERT_OPEN / QUOTE_TBD` |
| Gates GT3 363-3MGT-09 (J1 horizontal over-wall 18T/66T) | Verify US distributor stock (121T 9 mm, clears BOTH wall_left & eye/spec/*) | `G6 / STOCK_VERIFY / QUOTE_TBD` |
| Gates GT3 375-3MGT-09 (J3 base 20T/48T) | Verify US distributor stock (Motion / RS / MRO / Royal) before G6 freeze | `G6 / STOCK_VERIFY / QUOTE_TBD` |
| Gates GT3 381-3MGT-15 (J3 elbow 28T/38T) | Verify US SKU availability (127T 15 mm) | `G6 / STOCK_VERIFY / QUOTE_TBD` |
| Gates GT3 399-3MGT-09 (J2 base 20T/64T) | Verify US SKU availability (133T 9 mm) | `G6 / STOCK_VERIFY / QUOTE_TBD` |
| Single 6.35 mm A36 Steel Rear Sled (258(X)x380(Y) mm = 4.887 kg) & Z=76..86 Bridge | Domestic US laser/waterjet A36 steel (X in [-360,-102], Y in +-190, +3.20 mm clear of eye/spec/*) + 6061-T6 CNC bridge | `G6 / QUOTE_TBD` |
| Compact 64x24 mm Delrin AF Split Palm & B1-ConcaveV 7.100 mm 301SS + Smooth-On Dragon Skin 10 NV Tips | Domestic US CNC Delrin AF + 301SS + Smooth-On US silicone (0.450 mm/side clip-slot tol; upstream Lane D/E 2 kHz receipts noted tipClip=-1.43 mm transient compliance; friction BENCH_TBD; B1-Louver kept as regression baseline) | `G6 / G11 / G13 / BENCH_TBD` |

- **Invariants:** **`10/10 PASS`** (`all_invariants_pass = True`).
