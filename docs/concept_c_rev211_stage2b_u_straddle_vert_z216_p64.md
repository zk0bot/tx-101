# TX-101 Stage-2B Perfection v3 — `U_STRADDLE_VERT_Z216_P64` + `B1-ConcaveV` Live 3D OpenCASCADE & MuJoCo `4.2.0` Proof

> **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · Frozen Round-11 R2 `cad/tx101_concept_c_rev2_dome_study.py` **UNTOUCHED (`0` lines changed)** · Stage-1 Founder `HOLD` (`$0` spend) · Zero fabricated distributor quotes.

---

## 1. Live 3D OpenCASCADE B-Rep Verification (`U_STRADDLE_VERT_Z216_P64`, `OPT_140_155`)

- **Strict Single-Manifold (`is_manifold=True`, `shells=1`) & Torque-Continuous Assembly:** **`95/95`** watertight 1-shell manifold OCCT solids (`13.3496 kg` modeled B-Rep w/ single **`258(X)×380(Y)×6.35 mm`** A36 steel sled `X ∈ [-360, -102], Y ∈ ±190 mm` = **`4.8870 kg`**, **`0 kg` extra ballast**; `+1.9784 kg` allowance for fasteners/harness/PCB/shrouds to `15.328 kg` Lane D reference); **1 single connected BFS graph component** (`connected_components = 1`, `max_nearest_neighbor = 0.400 mm`, **`13/13` explicit shaft/gear/pinion kinematic torque links verified** — includes bolted `j1_bearing_tower` w/ `3.4 mm` solid upper bearing roof, conjugate `45°` bevels, `J1` `363-3MGT-09` over-wall belt, `brg_spacer_sleeve` + `brg_upper_retainer_cap` + spindle thrust shoulder, `PLG52` steel output shafts into bored `20T` pinions, single-manifold twin `turret_yoke_pos/neg`, `J5` steel output shaft into `wrist_flange`, and open-ended 1-shell `J6` saddle mount + coaxial X-axis `J6` motor + coplanar 3-gear spur train!).
- **Zero-Collision Verification (Including BOTH `wall_left` AND `eye/spec/*` Walls):** **`0.0000 mm³`** across **`4,465`** zero-pose pairs (`g=15 mm`), closed-jaw (`g=0 mm`), max-open (`g=22 mm = 44 mm`), **`31,599`** 9-pose extreme ROM pairs (incl. BOTH live `wall_left` `[-23.8,-13.8]` AND `eye/spec/*` `[-98.8,-88.8]` walls!), ALL **`9/9`** ISO 13050 belt corners (`3× b2 + 3× b3 + 3× el`), AND ALL **`8/8`** true-catalog dual-axis (`j2` + `j3`) Allied brake envelopes (`Miki BXW-02-10L Ø47×32/37`, `Miki BXW-03-10 Ø56×32/37`, `KEB Combistop 08 0B Ø40×26/31`, `Ogura MCNB-5G Ø45×25/30`, direct & `+5 mm` adapter!).
- **Exact `wall_left`, `eye/spec/*`, `ep411`, `12.0 mm` Bridge & `J1` Over-Wall Belt Checks (`dx = 0 mm`):** Front D-nose (`r = 39.5, x_min = -12.5, Z < 76 mm`) clears `wall_left` by **`+1.300 mm`** and stationary `ep411` (`r = 42.815 mm, Z < 76 mm`) by **`+3.315 mm`** across all `q1` *(above `Z = 76 mm`, rotating rear motor bay reaches `162.59 mm` at `q1 = 180°`)*. Rear `258(X)×380(Y)` A36 sled clears ALL `18/18` `eye/spec/*` walls by **`+3.200 mm`** (`j1_bearing_tower` clears by `+3.400 mm`). Over-wall `12.0 mm` 6061-T6 bridge (`Z = 76..88 mm`, `122.2 mm` clear tunnel span) clears BOTH walls by **`+16.000 mm`** with governing `102.2 mm` uplift-cantilever bore net-section FoS = **`6.4× >= 5.0×`** (`b_net = 28.2 mm`, `K_t = 1.8`, `δ = 9.02 µm` @ `100 N + 6 N·m`). Horizontal `J1` `18T/66T` `363-3MGT-09` belt (`Z = 62.5..71.5 mm`) clears BOTH walls by **`+2.500 mm`** (`FoS = 2.65×`).
- **`VERT_Z216` Vertical Motor Stack:** `M_j2 = (-95.0, 121.3058)` (`R = 134.1343 mm`) & `M_j3 = (-129.5918, 181.3883)` (`R = 134.1343 mm`) → **`c–c = 69.33 mm`** (`+15.33 mm` between `Ø54` cans; live 3D belt-to-opposite-motor clear **`41.01 / 39.32 mm`**), `87.0 mm` side-rails, Allied **KEB Combistop 08 0B** (`0.30 N·m`, DE/MN; ZERO `STEPPERONLINE SWB-01`).
- **Flush `64×24 mm` Palm + Full-Length `B1-ConcaveV` (`301SS` + Smooth-On `Dragon Skin 10 NV`):** Closed blade+pad pair width = **`7.100 mm`** (`< 8.000 mm` clip slot → **`+0.450 mm/side`** clearance), `g=0` opposing pad gap = **`+0.3625 mm`** (`0.0000 mm³` self-penetration, full-length `±0.45 rad` concave V-groove depth `0.3978 mm`). *Unified B1-ConcaveV (301SS 7.100 mm closed + US Smooth-On Dragon Skin 10 NV full-length symmetric +-0.45 rad concave V-pocket anchored to 5.888 mm floor ratio, +0.3625 mm g=0 gap, 0 self-penetration) is tracked strictly separately from stock Track A G11-FTO; B1-Louver (19/23 blind) is retained strictly as regression baseline; upstream Lane D/E 2 kHz receipts noted tipClip=-1.43 mm transient compliance; friction & abrasion remain BENCH_TBD.*

---

## 2. Exact `360°` 2D Convex-Hull Anti-Tip (`0 kg` Ballast), E-Stop Slam & Live MuJoCo `4.2.0` (`PAD_OFFSET_X = 119.5 mm`)

- **Exact `360°` 2D Convex-Hull Anti-Tip (`72` azimuths × `4` load cases, `0 kg` extra ballast):** Outstretched `500 g` (`q1=0°` **`+116.36 mm`**, `360°` min **`+108.08 mm`** @ `q1=220°`), folded back `0 g` (`q1=0°` **`+151.17 mm`**, `360°` min **`+69.69 mm`** @ `q1=220°`), governing `360°` worst-case (`folded_back_500g` @ `q1=220°`) = **`+56.96 mm >= 50.0 mm`** (`PASS`).
- **Live MuJoCo `4.2.0` (True `PAD_OFFSET_X = 119.5 mm`, `full_reach = 414.5 mm`, `mjEQ_WELD = 0`, `65 °C` hot caps):** `J2` **`59.2%`** (`2.433 N·m` / `4.1067 N·m`), `J3` **`56.2%`** (`2.233 N·m` / `3.971 N·m`), `J4` `63.5%` modeled (**`70.2%`** w/ full `0.3772 kg` hardware wrist, `< 85%` PASS), `3MGT` working FoS **`2.26× / 2.51× / 2.44×`** (`min 2.26×`), `H3` unreduced **`267.97 N <= 280 N`**, `J1 1.0 s` slew **`2.143 N·m`** (`<= 2.57 N·m` hot cap: **`True`**).
- **Open-Bay Thermal Screening (Uncorrupted Anchor, No Dome):** Non-brake motor+driver = **`22.9 W`** → w/ `KEB 08 0B` = **`25.9 W`** (`12 V PWM`) / **`34.9 W`** (`24 V full`), w/ `Miki BXW-02-10L` = **`26.1 W`** (`12 V PWM`) / **`35.7 W`** (`24 V full`), w/ `Ogura MCNB-5G` = **`40.9 W`** (`24 V full`).
- **Wegiel-30 Chess (True `119.5 mm` Pad Center, Exact `pad_tcp` Site):** Recommended standoff `x_near = 60.0 mm` (`a8 = 332.04 mm`) = **`64/64` grasp & `64/64` transit PASS** *(disclosed tight `x_near = 48.0 mm`: `64/64` grasp & `62/64` transit)*. Shared-kinematics 3-task zero-weld smoke test: **`3/3 PASS`** (`cube 5.21 mm`, `pin 0.94 mm`, `500 g 90.01 mm`, `0` hits; full `106/106` `wall_left` + `B1-ConcaveV` `2 kHz` verification is logged separately in independent Lane D/E blind receipts).
- **Allied Holding Brakes (`0.80` Static Hold + Dynamic E-Stop Slam Tipping FoS):** `Miki BXW-02-10L` (`0.25 N·m`, JP/MN) = static **`3.95×/4.38×`**, slam fwd/360° **`1.32×/0.62×`**; `KEB Combistop 08 0B` (`0.30 N·m`, DE/MN) = static **`4.73×/5.25×`**, slam fwd/360° **`1.10×/0.52×`**; `Ogura MCNB-5G` / `BXW-03-10` (`0.50 N·m`) = static **`7.89×/8.75×`**, slam fwd/360° **`0.66×/0.31×`** (**`< 1.0×` → MANDATORY DRV8873H active decel before brake engagement!**).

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
| Gates GT3 363-3MGT-09 (J1 horizontal over-wall 18T/66T) | Verify US distributor stock (121T 9 mm, clears BOTH wall_left & eye/spec/*); Ø13 mm backside idler fatigue check | `G2 / G6 / STOCK_VERIFY / QUOTE_TBD` |
| Gates GT3 375-3MGT-09 (J3 base 20T/48T) | Verify US distributor stock (Motion / RS / MRO / Royal) before G6 freeze; Ø13 mm backside idler fatigue check vs Ø18 mm Gates guideline | `G2 / G6 / STOCK_VERIFY / QUOTE_TBD` |
| Gates GT3 381-3MGT-15 (J3 elbow 28T/38T) | Verify US SKU availability (127T 15 mm, Ø18 mm compliant idler) | `G6 / STOCK_VERIFY / QUOTE_TBD` |
| Gates GT3 399-3MGT-09 (J2 base 20T/64T) | Verify US SKU availability (133T 9 mm); Ø13 mm backside idler fatigue check vs Ø18 mm Gates guideline | `G2 / G6 / STOCK_VERIFY / QUOTE_TBD` |
| Single 6.35 mm A36 Steel Rear Sled (258(X)x380(Y) mm = 4.887 kg) & 12.0 mm Z=76..88 Bridge | Domestic US laser/waterjet A36 steel (X in [-360,-102], Y in +-190, +3.20 mm clear of eye/spec/*) + 12.0 mm 6061-T6 CNC bridge | `G6 / QUOTE_TBD` |
| Compact 64x24 mm Delrin AF Split Palm & B1-ConcaveV 7.100 mm 301SS + Smooth-On Dragon Skin 10 NV Tips | Domestic US CNC Delrin AF + 301SS + Smooth-On US silicone (0.450 mm/side clip-slot tol; upstream Lane D/E 2 kHz receipts noted tipClip=-1.43 mm transient compliance; friction BENCH_TBD; B1-Louver kept as regression baseline) | `G6 / G11 / G13 / BENCH_TBD` |

- **Invariants:** **`10/10 PASS`** (`all_invariants_pass = True`).
