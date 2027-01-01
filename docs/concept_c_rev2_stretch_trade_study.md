# TX-101 Stage-2 `Concept C-Rev2.11` (`L1 = 161.3 / L2 = 182.0 mm`, Primary `426-3MGT-15`) Full B-Rep & Coupled MuJoCo Verification

> **Date:** 2027-01-01 (`Wave 28.2` — **UNANIMOUS Round-11 R2 `3/3 PASS (0 P0)`**) · **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · `mjEQ_WELD = 0`
> **Baseline (Current Default `--variant c_rev210`):** Signed-off Stage-2 [`Concept C-Rev2.10`](concept_c_rev2_panel_audit.md) (`L1 = 140.0 mm, L2 = 155.0 mm, R = 425.5 mm`, UNANIMOUS Round-10 `3/3 PASS`, [`concept_c_rev2_physics_results.json`](../simulation/concept_c_rev2_physics_results.json)).
> **Candidate (`--variant c_rev211`):** **`Concept C-Rev2.11`** (`L1 = 161.3 mm, L2 = 182.0 mm, R = 473.8 mm`, `+21.3 / +27.0 mm` link stretch; primary stock Gates PowerGrip GT3 **`426-3MGT-15`** elbow belt + Gates-compliant `Ø18.0 mm` smooth flat backside roller + proximal 6061 `f_cross_tie`; identical `Ø272/Ø268 mm` circular saucer, identical USMCA `Pittman 14203 + PLG52 + SWB-01` drives, identical `90×32 mm` 3-axis CNC open-front split-palm captured-rack gripper; **complete lifecycle hub: [`docs/concept_c_rev211_release_index.md`](concept_c_rev211_release_index.md)**; primary artifacts: [`concept_c_rev211_physics_results.json`](../simulation/concept_c_rev211_physics_results.json), [`concept_c_rev211_wegiel30_parity_results.json`](../simulation/concept_c_rev211_wegiel30_parity_results.json), [`concept_c_rev211_hf_truecol_summary.json`](../simulation/concept_c_rev211_hf_truecol_summary.json)).

---

## 1. Recommendation (Preferred Choice)

- **Recommended Option:** **With UNANIMOUS Round-11 R2 blind 3-seat sign-off complete (`3/3 PASS`, `0 P0`), adopt `Concept C-Rev2.11` (`L1 = 161.3 mm, L2 = 182.0 mm, R = 473.8 mm`, `--variant c_rev211`) as the Stage-2 Extended-Reach baseline while keeping `C-Rev2.10` (`140.0/155.0`) preserved bit-identically as the compact-reach default (`--variant c_rev210`) in `tx101_concept_c_rev2_dome_study.py`.**
- **Rationale:** Stretching only the two straight aluminum link rails + ABS clamshells (`+86.9 g` exact OCCT B-Rep mass delta `10.1571 → 10.2440 kg`, including a real `Ø18.0 mm` steel backside roller + `+1.6 mm` stadium guard blister + 6061 proximal forearm cross-tie `f_cross_tie`; zero saucer/motor/gripper redesign) hits the exact mechanical & workspace Pareto optimum:
  1. **Primary Stock Gates GT3 Belt & Gates-Compliant Backside Idler:** At `C = 161.3 mm` (`24T → 44T`, `R1 = 11.459 mm`, `R2 = 21.008 mm`), exact open-belt pitch length is **`425.166 mm`**, giving **`+0.834 mm` positive take-up slack** on primary stock Gates PowerGrip GT3 **`426-3MGT-15`** (`142T`, `426.000 mm`, avoiding HTD-3M substitution and unmountable `-0.55 mm` interference). The real **`Ø18.0 mm` (`R = 9.0 mm`)** smooth flat backside roller at `(x = 115.0, z = 17.1 mm)` engages the deflected belt solid (`20.7°` wrap) and absorbs the entire ISO 13050 `±0.50 mm` belt length tolerance (`425.5–426.5 mm`) inside just `2.84 mm` of vertical slotted travel (`z_i = 18.58 → 15.74 mm`).
  2. **100% Interference-Free 99-Solid B-Rep:** Passes all **`99/99`** single-manifold OpenCASCADE solids with **`39,825/39,825 = 0.0000 mm³`** across zero-pose (`4,851`), 3 gripper strokes (`828`), and 9 extreme ROM sweeps (`34,146`), with forearm vent slots centered directly over `j4_motor` (`vx = 96, 118, 140 mm`) and `f_cross_tie` at `X = 62.0 mm` restoring `>2.5×` forearm lateral Vierendeel stiffness.
  3. **Full `Wegiel Royal 30` Corner-to-Corner Zero-Weld Parity:** Reproducible repo benchmark [`tx101_concept_c_rev210_wegiel30_parity.py --variant c_rev211`](../simulation/tx101_concept_c_rev210_wegiel30_parity.py) passes **`8/8 (100%)`** with `0` welds, `0` saucer hits, `0.00 mm` neighbor shift across all 6 crowded pieces, fallen `65.0 mm` King inside native `69.60 mm` stroke (`1.82 mm`, `0` shims), and **`a8` far-corner roundtrip (`400, -105 mm, r = 413.55 mm` conservative `300 mm` outer envelope > `295 mm` `WEGIEL30_SPEC` `411.13 mm`; lone piece on flat `z = 0` tabletop to capture `(215, -175), r = 277.22 mm`)** at **`4.04 / 5.10 mm` XY error, `R_zz = 1.0000` upright on both legs, `90.1%` hot `J2`**.
  4. **TRUE-`Ø272 mm`-Collision HF Sweep Dominance (`100.0%` Clear in BOTH Modes, Wave 31):** Reaches **`45/45 (100.0%)`** on Mode A (`dx = 0 mm`: `block 16/16`, `ring 25/25`, `tool 4/4`) and **`66/66 (100.0%)`** on Mode B (`dx = -80 mm`, **`+31` scenes / `+47.0` pts** over `C-Rev2.10`'s `35/66`: **`block 18/18`**, **`eye 8/8`**, **`ring 25/25`**, **`tool 15/15`**; `0` welds, `0` mid-rollout saucer hits verified across all `111/111` clear episodes) via 3 pure, scene-agnostic trajectory upgrades (face-aligned cube yaw + mid-descent `J6` hood clearance check, high-arc peg-clearance transit, and tilt-matched horizontal ring drop `R_drop = R_pick` + `dz_ring` compensation — ZERO hardware/object/criteria edits).
  5. **Coupled MuJoCo `4.2.0` + `H3` + `J1` Slew Clarity:** Passes every coupled torque, brake, steady belt, static-balance, and 3D-eigenvalue `H3` gate with **dynamic stretched arm collision capsules** (`upper_col 0.026..0.10930 m`, `fore_col 0.05050..0.14900 m`), improving non-singular unreduced `H3` margin by **`30.0 N`** (`278.80 → 248.85 N` vs `280 N` limit). At full `473.8 mm` reach with `500 g`, `J1` `90°` cubic smoothstep slew exceeds `2.57 N·m` continuous at `1.00 s` (`2.608 N·m`, `101.5%`, `j1_pass_with_500g = false`), clears continuous torque with a **`1.10 s` motor-torque slew cap** (`2.155 N·m`, `83.9%` — motor-torque-only, NOT SLS), and under **ISO/TS 15066 `0.40 m/s` SLS** (`1.86 s` constant-speed lower bound / **`2.79 s` cubic smoothstep `v_peak <= 0.40 m/s`**) draws only **`0.335 N·m` (`13.0%`)**.
- **Alternative (Keep `Concept C-Rev2.10` `140.0/155.0`):** Retains higher `J2` thermal (`69.6%` vs `82.3%`) and `3MGT` working-tension (`1.92×` vs `1.63×`) margins and `1.00 s` `J1` `90°` slew (`83.3%`), but leaves `Wegiel Royal 30` far corners `a8/h8` unreachable (`52/64`, `-35.8 mm` short) outside the `Ø272 mm` saucer and leaves `H3` non-singular unreduced margin tight (`278.80 N` vs `280 N`).

---

## 2. Exact Live OCCT B-Rep & Coupled MuJoCo `4.2.0` Head-to-Head (`500 g`, `65 °C` Amb, `mjEQ_WELD = 0`)

| Metric | `Concept C-Rev2.10` (`140.0 / 155.0 mm`, Primary JSON) | `Concept C-Rev2.11` (`161.3 / 182.0 mm`, Primary JSON) | Gate / Limit | Verdict |
| :--- | :---: | :---: | :---: | :---: |
| **OCCT Solids / All-Pairs + 9 ROM Clashes** | `98/98` single-solid · `38,944/38,944 = 0.0000 mm³` | **`99/99` single-solid · `39,825/39,825 = 0.0000 mm³`** | `0.0000 mm³` | **PASS** |
| **Exact OCCT Total Robot Mass** | `10.1571 kg` | **`10.2440 kg`** (`+86.9 g` incl. `Ø18` roller, stadium blister & `f_cross_tie`) | — | Negligible |
| **Max Horizontal Reach (`R`)** | `425.5 mm` | **`473.8 mm`** (`+48.3 mm`) | — | `+11.4%` reach |
| **Coupled Coaxial `J2` Worst-Case (`500 g`, `65 °C`)** | `3.217 N·m` (`69.6%`) | **`3.801 N·m` (`82.3%`)** | `<= 4.62 N·m` (`100%`) | **PASS** (`17.7%` hot margin) |
| **Coupled `J3` Worst-Case (`500 g`, `65 °C`)** | `2.592 N·m` (`58.0%`) | **`2.954 N·m` (`66.1%`)** | `<= 4.47 N·m` (`100%`) | **PASS** (`33.9%` hot margin) |
| **`J4` Worst-Case (`500 g`, Hot)** | `0.882 N·m` (`78.1%`) | **`0.882 N·m` (`78.1%`)** | `<= 1.13 N·m` (`100%`) | **PASS** (identical wrist) |
| **`J1` `M11` (`500 g` Full Reach) & `90°` Slew** | `0.22728 kg·m²` · `2.142 N·m` (`83.3%` @ `1.00 s`, RMS `1.237`) | `0.27672 kg·m²` · `2.608 N·m` (`101.5%` @ `1.00 s`, RMS `1.506`, FAIL) → **`2.155 N·m` (`83.9%` @ `1.10 s` motor cap)**; SLS `0.40 m/s`: `1.86 s` const-speed LB / **`2.79 s` cubic (`0.335 N·m`, `13.0%`)** | `<= 2.57 N·m` cont. | **PASS** (`1.10 s` motor cap / `2.79 s` cubic SLS) |
| **`SWB-01` Rear Brake FoS (`J2 / J3`)** | `3.36× / 4.24×` | **`2.84× / 3.72×`** | `>= 2.0×` | **PASS** |
| **Gates `3MGT` Steady Working FoS (`J2 9mm / J3b 9mm / J3e 15mm`)** | `1.92× / 2.43× / 2.43×` | **`1.63× / 2.13× / 2.13×`** | `>= 1.5×` *(G2/G3 bench gate)* | **PASS** |
| **Exact Elbow `3MGT-15` Pitch Length (`24T → 44T`) & Belt** | `382.65 mm` (`384-3MGT-15`, `+1.35 mm` slack) | **`425.17 mm`** (primary stock Gates GT3 **`426-3MGT-15`**, `+0.834 mm` slack, `Ø18.0 mm` backside roller, `2.84 mm` travel across `±0.50 mm` tol.) | Primary Gates GT3 | **PASS** |
| **Dome Steady Heat Budget (`65 °C` Amb Screening)** | `28.5 W` | **`34.3 W`** *(I²R-scaled for higher `J2/J3` copper loss; G5 soak req.)* | `G5` bench soak | **SCREENING PASS** |
| **ISO/TS 15066 `H3` (`500 g`, All 6 Poses)** | Hand `84.85 N` · Unred `278.80 N` · Pinch `104.55 N` · Skull `121.86 N` | **Hand `84.85 N` · Unred `248.85 N` · Pinch `98.08 N` · Skull `121.86 N`** | `<= 280 / 280 / 140 / 130 N` | **PASS** (`+30 N` better unred!) |
| **Static Unclamped Balance (`0 g / 500 g`)** | `+112.50 / +93.64 mm` | **`+107.28 / +86.57 mm`** inside `R=136 mm` | `> 15 mm` *(clamp req. for powered ops)* | **PASS** |
| **Zero-Weld 3-Task Rollout (`cube / pin / 500 g`, Full Stretched Capsules)** | `3/3 PASS` (`0.55 mm` cube, `2.18 mm` pin, `95.55 mm` lift, `0` hits) | **`3/3 PASS`** (`0.86 mm` cube, `2.38 mm` pin, `95.51 mm` lift, `0` welds, `0` illegal hits) | `3/3 PASS` | **PASS** |
| **`Wegiel Royal 30` Live Zero-Weld Benchmark** | `8/8 PASS` (`52/64` squares; far `r = 319 mm`, `-35.8 mm` short on `a8/h8`) | **`8/8 PASS` (`64/64` squares!)** — 6 crowded pieces `0.00 mm` shift + fallen `65 mm` King (`1.82 mm`, `0` shims) + **`a8` `r = 413.55 mm` roundtrip (`4.04 / 5.10 mm`, `R_zz = 1.0000`, `90.1%` `J2`, `0` hits)** | `64/64` | **FULL PARITY UNLOCKED** |
| **TRUE-`Ø272 mm` HF Mode A (`dx = 0 mm`, hot cont.)** | `43/45 (95.6%)` clear (`block 14/16, ring 25/25, tool 4/4`) | **`45/45 (100.0%)` clear** (`block 16/16, ring 25/25, tool 4/4`) | `45/45` | **`+2` (`100.0%`!)** |
| **TRUE-`Ø272 mm` HF Mode B (`dx = -80 mm`, hot cont.)** | `35/66 (53.0%)` clear (`block 16/18, eye 3/8, ring 1/25, tool 15/15`) | **`66/66 (100.0%)` clear** (`block 18/18, eye 8/8, ring 25/25, tool 15/15`, `0` welds, `0` mid-rollout saucer hits) | `66/66` clear | **`+31` scenes (`100.0%`!)** |

---

## 3. Geometry Deltas vs `Concept C-Rev2.10` (`--variant c_rev211`)

- **Upper Arm (`L1_MM = 161.3 mm`, `+21.3 mm`):** `u_tie_x = 78.65 mm`; Gates-compliant **`Ø18.0 mm` (`R = 9.0 mm`) smooth flat backside roller** at `(u_idler_x = 115.0 mm, u_idler_z = 17.1 mm)` on `M5` axle (`R = 2.5 mm`) with flush `-19.20 mm` slotted spine mount (`Y = -17.45`, `0.00 mm` proud; `2.84 mm` vertical travel covers full ISO 13050 `±0.50 mm` tolerance of primary stock `426-3MGT-15`); single-manifold deflected belt solid (`_deflected_belt_loop_xz`, `20.7°` wrap, `+0.25 mm` CAD gap); **`+1.6 mm` elongated vertical stadium guard blister (`z = 17.1..18.7 mm`, `R_out/R_in = 11.2/9.6 mm`) & slotted `-Y` axle bore** (`0.0000 mm³` B-Rep clearance verified across `425.5 / 426.0 / 426.5 mm` extremes AND `q3 = -115°` ROM); upper clamshell `u_sh_x1 = 100.5 mm` (`+3.3 mm` axial clearance to blister).
- **Forearm (`L2_MM = 182.0 mm`, `+27.0 mm`):** `f_sh_x0 = 50.5 mm` (`+2.5 mm` proximal trim clearing elbow guard at `q3 = -115°`), `f_sh_x1 = 149.0 mm`; all 3 cooling vent slots centered over `j4_motor` (`vx = 96.0, 118.0, 140.0 mm`); new 6061-T6 proximal **`f_cross_tie`** (`X = 62.0 mm`, `16.0 × 47.6 × 10.0 mm`, bolted between `f_spine_pos/neg` at `Y = ±24.0 mm`) restoring `>2.5×` lateral Vierendeel stiffness; `J4` motor / thermal saddle / bevel pinion / bevel drum guard shifted `+27.0 mm` along `+X`.
- **Zero changes** to `Ø272/Ø268 mm` base/turret saucer, `Pittman 14203 + PLG52 + SWB-01` motors/brakes, `J2/J3` base `3MGT-09` belts, `J4/J5/J6` wrist, or the `90×32 mm` 3-axis CNC split-palm captured-rack gripper (`[0.60, 69.60] mm` stroke).
- **Physical Bench Gates Still `OPEN` (`G2–G15`):** All results above are `SIM_SCREENING_ONLY`. Hardware `PL d` SLS/STO supervision (`G4/G9`), `3MGT` tooth-ratcheting E-stop bench verification (`G2/G3`), `65 °C` dome (`34.3 W` screening budget) + `J6` thermal soaks (`G5/G10`), and Stage-1 Founder `HOLD` remain strictly enforced.

---

## 4. Independent Blind 3-Seat Expert Panel Sign-Off (`Round-11 R2` — UNANIMOUS `3/3 PASS`, `0 P0`)

| Blind Seat | Scope | Round-11 R1 | Round-11 R2 Verdict | Non-Blocking `G2–G6` Detail-Drawing / Bench Watch Items |
| :--- | :--- | :---: | :---: | :--- |
| **Seat 1** | Mechanical CAD, DFM, Belt Geometry & ROM Clearance | `FAIL` (`1 P0`: `C=165` belt pitch) | **`PASS` (`0 P0`, `3 P1`)** | **Wave 29 CLOSED P1-1 & P1-2 in B-Rep:** `+1.6 mm` stadium blister (`z=17.1..18.7 mm`) & `-Y` axle slot verified `0.0000 mm³` across all 3 ISO 13050 extremes (`425.5/426.0/426.5 mm`, `z_i=18.58/17.07/15.74 mm`) + `q3=-115°` ROM, and flush `-19.20 mm` bracket face (`0.00 mm` proud); Class 10.9 M5 shoulder bolt / straddle option & `Ø18 mm` flex life tracked in [`docs/concept_c_rev26_g6_detail_pack.md`](concept_c_rev26_g6_detail_pack.md) §3 (`G2/G3/G6`). |
| **Seat 2** | Coupled Dynamics, Thermal, Brake, Belt & ISO/TS 15066 Safety | `FAIL` (`1 P0`: static capsules) | **`PASS` (`0 P0`, `3 P1`)** | Verify worst-case hot-spot margin at `34.3 W` in `G5` dome soak (step to higher-static-pressure 40×20 mm fan if hot spots approach `65 °C`); validate `3MGT` E-stop tooth-ratcheting & backside-idler flex in `G2/G3`; round firmware cubic SLS slew cap up (`>= 2.80 s`). |
| **Seat 3** | Sim-Parity, Wegiel-30 Chess, HF Corpus & Repo Hygiene | `FAIL` (`2 P0`: doc parity & scratch Wegiel-30) | **`PASS` (`0 P0`, `4 P1`)** | `100%` exact parity across all 17 table rows & all 4 primary JSONs; live `4/4` pytest verified; repo Wegiel-30 `--variant c_rev211` (`8/8 PASS`) & CAD right-handed `-0.0093/-0.0191` hood verified; chess bench audit synced to `161.3/182.0` (`40°/45°` `64/64`). |

---

## 5. Incremental BOM & Cost-Delta Rollup (`Concept C-Rev2.11` vs `C-Rev2.10` — Paper Estimate)

> **Honesty Note:** All base, turret saucer (`Ø272/Ø268 mm`), twin USMCA `Pittman 14203 + PLG52 + SWB-01` drives, `J2/J3` base `3MGT-09` belts, `J4–J6` wrist, and `90×32 mm` 3-axis CNC split-palm captured-rack gripper parts (`73/73` STLs) are **100% identical** (`$0.00` delta). Dollar ranges below are **engineering paper estimates** (not distributor quotes; zero purchases or supplier outreach executed).

| Delta Item | `Concept C-Rev2.10` (`140.0 / 155.0 mm`) | `Concept C-Rev2.11` (`161.3 / 182.0 mm`) | Est. Qty 1 Delta | Est. Qty 100 Delta |
| :--- | :--- | :--- | :---: | :---: |
| **Elbow Belt (`15 mm` Gates GT3)** | `384-3MGT-15` (`128T`) | Primary stock **`426-3MGT-15`** (`142T`, `+14T`) | `+$0.50 to +$1.50` | `+$0.25 to +$0.60` |
| **Elbow Backside Idler & Hardware** | `Ø8.4 mm` roller + `M4` eccentric bolt | Gates-compliant **`Ø18.0 mm` smooth flat roller** (`2× 625-2RS` `Ø5×Ø16×5 mm` + ground `Ø18.0 mm` steel sleeve) + **≥Class 10.9 `M5` shoulder bolt** + hardened steel slotted bracket | `+$2.50 to +$5.50` | `+$1.00 to +$2.00` |
| **Upper & Forearm `6061-T6` Spines** | `140.0` / `155.0 mm` laser-cut twin rails (`3.5 mm`) | `161.3` / `182.0 mm` laser-cut twin rails (`+21.3 / +27.0 mm`, `+28 g` Al) | `+$0.80 to +$2.00` | `+$0.35 to +$0.80` |
| **Proximal Forearm `f_cross_tie`** | *(none)* | `6061-T6` `16 × 47.6 × 10 mm` cross-tie (`20.6 g`) + `4× M3×10` + `2× Ø3` dowels | `+$3.50 to +$7.50` | `+$1.10 to +$2.20` |
| **Clamshells & Stadium Elbow Guard** | `u_shell` `60.5 mm`, `f_shell` `74.0 mm`, circular blister | `u_shell` `74.5 mm`, `f_shell` `98.5 mm` (`+1.6 mm` stadium blister, `+12 g` PC-ABS) | `+$0.50 to +$1.50` | `+$0.15 to +$0.40` |
| **Total Incremental BOM Delta** | **Baseline (`$1,050–$1,480` Qty 1 / `$680–$940` Qty 100)** | **`Concept C-Rev2.11` (`+86.9 g` exact OCCT mass)** | **`+$7.80 to +$18.00`** (`~+0.8%–1.2%`) | **`+$2.85 to +$6.00`** (`~+0.4%–0.6%`) |

> **Full 99-Part OpenCASCADE Manufacturing Schedule, COTS/G6 Kitting, Commissioning Contract & Offline Browser Tools:** See [`docs/concept_c_rev211_manufacturing_schedule.md`](concept_c_rev211_manufacturing_schedule.md) & [`docs/concept_c_rev211_part_schedule.json`](concept_c_rev211_part_schedule.json) (`87/99` parts `UNCHANGED`, `11` `MODIFIED`, `1` `NEW` `f_cross_tie`; `34/34` CNC billet BTF audit), [`docs/concept_c_rev211_hardware_kit.md`](concept_c_rev211_hardware_kit.md) (`46/46` modeled COTS + `3/3` ISO 13050 belts + `19` `G6` kitting bins), [`docs/concept_c_rev211_commissioning_contract.md`](concept_c_rev211_commissioning_contract.md) (`10/10` firmware safety invariants & `G2–G15` bench gates), [`docs/concept_c_rev211_assembly_runbook.md`](concept_c_rev211_assembly_runbook.md) (`99/99`-part step-by-step bench build runbook), [`docs/concept_c_rev211_harness_and_umbilical_spec.md`](concept_c_rev211_harness_and_umbilical_spec.md) (`Ø36/Ø20 mm` umbilical fill, `65 °C` drop & RS-485 audit), [`docs/concept_c_rev211_maintenance_and_spares.md`](concept_c_rev211_maintenance_and_spares.md) (modular field serviceability & `59`-pc bench spare kit), and the zero-CDN offline interactive browser tools [`tools/rev211-bom-explorer/index.html`](../tools/rev211-bom-explorer/index.html) & [`tools/rev211-coax-inspector/index.html`](../tools/rev211-coax-inspector/index.html).

---

## 6. Live `8/8` Challenging Zero-Weld Physics Benchmark on `Concept C-Rev2.11` (`Wave 30`)

Executed natively in **MuJoCo `4.2.0`** via [`simulation/tx101_concept_c_rev211_challenging_tasks.py`](../simulation/tx101_concept_c_rev211_challenging_tasks.py) → [`simulation/concept_c_rev211_challenging_tasks_results.json`](../simulation/concept_c_rev211_challenging_tasks_results.json) (wired into `pytest` in [`software/test_tx101_concept_c_rev2.py`](../software/test_tx101_concept_c_rev2.py)) with **TRUE `Ø272/Ø268 mm` circular saucer collision**, **coupled coaxial `<tendon><fixed>` (`c = 24/44 = 0.5455`)**, **exact hot `65 °C`-ambient continuous torque caps (`±2.57 / ±4.62 / ±4.47 / ±1.13 / ±0.45 N·m` + `±21.4 N` jaws)**, **`mjEQ_WELD = 0`**, and **`0` saucer hits**:

| # | Challenging Task | Verdict | Key Verified `Concept C-Rev2.11` Metrics (`mjEQ_WELD = 0`, `0` Saucer Hits) |
|---:|---|:---:|---|
| 1 | **`wire_routing_dual_clip`** | **PASS** | Flexible 5-link hinge wire lifted `z = 55.3 mm`, routed cleanly inside `±12 mm` dual clips (`y = -3.4 mm, x = 252.3 mm`) |
| 2 | **`fragile_egg_soft_close`** | **PASS** | Realistic **horizontal-resting** `58 g` egg (`z = 22 mm`); `G11-FTO` stopped at **`2.23 N/jaw`** (`<< 6.0 N` break), lifted `z = 83.0 mm` |
| 3 | **`hex_driver_j5_socket_insert`** | **PASS** | `65 g` brass driver lifted, `J5` rolled `90°`, seated at `(274.7, 58.5, 26.3) mm` inside `(270, 65) mm` socket |
| 4 | **`singularity_500g_hold`** | **PASS** | Full horizontal extension **`473.6 mm` reach** holding `500 g` (`coax_tau_j2 = 3.802 N·m = 82.3%` hot cont., `tau_j3 = 2.959 N·m`, `σ_min = 0.002`) + damped exit |
| 5 | **`human_bump_backdrive`** | **PASS** | Mid-carry external bump → independent observer `obs_tau = 2.57 N·m`, `lag = 0.247 rad`, `backdrive = True`, **`recover_err = 0.00°`** |
| 6 | **`ring_peg_3block_tower`** | **PASS** | 3-cube zero-weld vertical tower (`z = 14.6, 44.1, 73.8 mm`), top-layer error **`2.6 mm`** |
| 7 | **`occluded_broom_sweep_rescue`** | **PASS** | Collision-aware `j5 = +153°` hood flip clears `shelf_wall`; lateral sweep pushes occluded `16 mm` ball **`80.6 mm`** (`>= 30 mm`) |
| 8 | **`chess_crowded_rank_pick_place`** | **PASS** | `7.5"` (`23.8 mm`) crowded-rank **`45°` diagonal pick WITH STOCK `14.0 × 6.4 mm` BLADES** (`0` bolt-on tips!): **`err = 1.28 mm`**, **`max_nb_shift = 0.00 mm`** |

---

## 7. One-Command Open-Source Release Pack Exporter (`URDF + MJCF + STLs + STEP`, Wave 32)

Builders and simulation engineers can export a complete, zero-binary-in-git release bundle for either **`Concept C-Rev2.11`** (`--variant c_rev211`, default) or **`Concept C-Rev2.10`** (`--variant c_rev210`) into any external directory outside git:

```sh
python cad/export_concept_c_rev2_release_pack.py --variant c_rev211 --out /tmp/tx101_c_rev211 --with-link-meshes --with-parts --with-step
python cad/tx101_concept_c_rev211_laser_dxfs.py --variant c_rev211 --out /tmp/tx101_c_rev211_dxfs
```

Generates **`111` files** (`tx101_concept_c_rev211.urdf` with exact live OCCT inertias, hot `65 °C` effort limits, mimic dual-slide jaws, & 8 merged link visual STLs; coupled `tx101_concept_c_rev211.xml` MJCF with `<tendon><fixed>`; `99` single-manifold per-part STLs; `99/99` valid AP214/AP242 STEP assembly `4.07 MB`; and SHA-256 `release_manifest.json`) plus **`9/9` verified R2010 `mm`-unit laser-cut 6061-T6 flat-plate DXFs + `4/4` zero-overlap gauge-nested sheet DXFs** (`3.5 / 5.0 / 6.0 / 8.0 mm` gauges, `5.0 mm` kerf/border, `0.0000%` 2D-area-vs-3D-volume parity, re-parsed via `ezdxf`), verified directly by `pytest` (`software/test_tx101_concept_c_rev2.py`) loading both URDF and MJCF natively into **MuJoCo `4.2.0`** (`reach = 473.80 mm`, `J2_Z = 216.00 mm`, `mass = 10.2440 kg`, `ntendon = 2`). *(Honesty fence unchanged: `SIM_SCREENING_ONLY`, `G2–G15 OPEN`, `stage2_full_metal_ready = false`.)*
