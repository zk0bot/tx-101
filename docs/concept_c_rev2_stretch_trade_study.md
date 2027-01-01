# TX-101 Stage-2 `Concept C-Rev2.11` (`+25/+25 mm` Link Stretch) Full B-Rep & Coupled MuJoCo Verification

> **Date:** 2027-01-01 (`Wave 27–28`) · **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · `mjEQ_WELD = 0`
> **Baseline (Current Default `--variant c_rev210`):** Signed-off Stage-2 [`Concept C-Rev2.10`](concept_c_rev2_panel_audit.md) (`L1 = 140.0 mm, L2 = 155.0 mm, R = 425.5 mm`, UNANIMOUS Round-10 `3/3 PASS`, [`concept_c_rev2_physics_results.json`](../simulation/concept_c_rev2_physics_results.json)).
> **Candidate (`--variant c_rev211`, Pending Round-11 Blind 3-Seat Sign-Off):** **`Concept C-Rev2.11`** (`L1 = 165.0 mm, L2 = 180.0 mm, R = 475.5 mm`, `+25 mm` per link; identical `Ø272/Ø268 mm` circular saucer, identical USMCA `Pittman 14203 + PLG52 + SWB-01` drives, identical `90×32 mm` 3-axis CNC open-front split-palm captured-rack gripper, [`concept_c_rev211_physics_results.json`](../simulation/concept_c_rev211_physics_results.json)).

---

## 1. Recommendation (Preferred Choice)

- **Recommended Option:** **Keep `C-Rev2.10` (`140/155`) as default until Round-11 blind 3-seat sign-off completes, then promote `Concept C-Rev2.11` (`L1 = 165.0 mm, L2 = 180.0 mm, R = 475.5 mm`) as the Stage-2 Extended-Reach baseline.**
- **Rationale:** The `Ø272 mm` circular saucer's `r_clear >= 145 mm` keep-out pushes full-size desktop workspaces (`295 mm` `Wegiel Royal 30` wooden chess board and `-80 mm` open-bench HF tasks) `70–80 mm` further outward than legacy `SO-101`'s `Ø112 mm` pedestal. Stretching only the two straight aluminum link rails + ABS clamshells by `+25 mm` each (`+66.7 g` exact OCCT B-Rep mass, `~$2` material delta, standard off-the-shelf `432-3MGT-15` / `435-3MGT-15` Gates elbow belt, zero saucer/motor/gripper redesign):
  1. Passes **all 98 single-manifold OpenCASCADE solids** with **`38,944/38,944 = 0.0000 mm³` interference-free** across zero-pose, 3 gripper strokes, and 9 extreme ROM sweeps (`+0.6 mm` elbow idler lift `z = 26.1 mm` + `+2.5 mm` proximal forearm clamshell trim `x_0 = 50.5 mm`).
  2. Improves arm-to-saucer visual balance (more slender, cobot-like proportions over the identical `Ø272 mm` saucer).
  3. Unlocks **live zero-weld `64/64 (100%)` `Wegiel Royal 30` corner-to-corner parity**, including **`a8` far-corner roundtrip (`x = 400 mm, y = -105 mm, r = 413.55 mm` at `wood_near = 145 mm`)** with tangential `±Y` vertical pads (`R_zz = 1.0000` upright on both legs, `5.53 / 7.89 mm` XY error, `0` welds, `0` saucer hits, `88.7%` hot continuous `J2`).
  4. Lifts TRUE-`Ø272 mm`-collision HF Mode A (`dx = 0`) to **`45/45 (100.0%)`** and jumps Mode B (`dx = -80 mm`) by **`+21` scenes (`53.0% → 84.8%`)**.
  5. Passes every coupled MuJoCo `4.2.0` torque, brake, belt, static-balance, and ISO/TS 15066 `H3` gate, requiring only a **`1.10 s` minimum `90°` `J1` slew cap** (`84.1%` continuous; note that ISO/TS 15066 `0.40 m/s` SLS ALREADY enforces `>= 1.87 s` at full `475.5 mm` reach → `29.2%` `J1` torque).
- **Alternative (Keep `Concept C-Rev2.10` `140/155`):** Retains slightly higher `J2` thermal (`69.6%` vs `82.0%`) and `3MGT` working-tension (`1.92×` vs `1.63×`) margins and `1.00 s` `J1` `90°` slew (`83.3%`), but leaves `Wegiel Royal 30` far corners `a8/h8` unreachable (`52/64`, `-35.8 mm` short) outside the `Ø272 mm` saucer.

---

## 2. Exact Live OCCT B-Rep & Coupled MuJoCo `4.2.0` Head-to-Head (`500 g`, `65 °C` Amb, `mjEQ_WELD = 0`)

| Metric | `Concept C-Rev2.10` (`140 / 155 mm`, Signed-Off) | `Concept C-Rev2.11` (`165 / 180 mm`, Live OCCT + MuJoCo) | Gate / Limit | Verdict |
| :--- | :---: | :---: | :---: | :---: |
| **OCCT Solids / All-Pairs + 9 ROM Clashes** | `98/98` single-solid · `38,944/38,944 = 0.0000 mm³` | **`98/98` single-solid · `38,944/38,944 = 0.0000 mm³`** | `0.0000 mm³` | **PASS** |
| **Exact OCCT Total Robot Mass** | `10.1417 kg` | **`10.2084 kg`** (`+66.7 g`) | — | Negligible |
| **Max Horizontal Reach (`R`)** | `425.5 mm` | **`475.5 mm`** (`+50.0 mm`) | — | `+11.8%` reach |
| **Coupled Coaxial `J2` Worst-Case (`500 g`, `65 °C`)** | `3.216 N·m` (`69.6%`) | **`3.787 N·m` (`82.0%`)** | `<= 4.62 N·m` (`100%`) | **PASS** (`18.0%` hot margin) |
| **Coupled `J3` Worst-Case (`500 g`, `65 °C`)** | `2.591 N·m` (`58.0%`) | **`2.916 N·m` (`65.2%`)** | `<= 4.47 N·m` (`100%`) | **PASS** (`34.8%` hot margin) |
| **`J4` Worst-Case (`500 g`, Hot)** | `0.882 N·m` (`78.1%`) | **`0.882 N·m` (`78.1%`)** | `<= 1.13 N·m` (`100%`) | **PASS** (identical wrist) |
| **`J1` `M11` (`500 g` Full Reach) & `90°` Slew** | `0.22719 kg·m²` · `2.141 N·m` (`83.3%` @ `1.0 s`) | `0.27739 kg·m²` · `2.614 N·m` (`101.7%` @ `1.0 s`, RMS `1.509`) → **`2.161 N·m` (`84.1%` @ `1.10 s`)**; **`0.750 N·m` (`29.2%` @ `1.87 s` SLS `0.40 m/s`)** | `<= 2.57 N·m` cont. | **PASS** (`1.10 s` slew cap / `1.87 s` SLS) |
| **`SWB-01` Rear Brake FoS (`J2 / J3`)** | `3.36× / 4.25×` | **`2.85× / 3.77×`** | `>= 2.0×` | **PASS** |
| **Gates `3MGT` Steady Working FoS (`J2 9mm / J3b 9mm / J3e 15mm`)** | `1.92× / 2.43× / 2.43×` | **`1.63× / 2.16× / 2.16×`** | `>= 1.5×` *(G2/G3 bench gate)* | **PASS** |
| **Elbow `3MGT-15` Pitch Length (`24T → 44T`)** | `382.2 mm` (`384-3MGT-15`) | **`432.2 mm`** (`432-3MGT-15` / `435-3MGT-15`) | Standard COTS | **PASS** |
| **ISO/TS 15066 `H3` (`500 g`, All 6 Poses)** | Hand `84.85 N` · Unred `250.3 N` · Pinch `98.1 N` · Skull `121.86 N` | **Hand `84.85 N` · Unred `247.93 N` · Pinch `96.93 N` · Skull `121.86 N`** | `<= 280 / 280 / 140 / 130 N` | **PASS** (tighter margin!) |
| **Static Unclamped Balance (`0 g / 500 g`)** | `+109.76 / +91.15 mm` | **`+107.61 / +86.74 mm`** inside `R=136 mm` | `> 15 mm` *(clamp req. for powered ops)* | **PASS** |
| **Zero-Weld 3-Task Rollout (`cube / pin / 500 g`)** | `3/3 PASS` (`0` welds, `0` illegal hits) | **`3/3 PASS`** (`0.79 mm` cube, `2.29 mm` pin, `95.54 mm` `500 g` lift, `0` welds, `0` illegal hits) | `3/3 PASS` | **PASS** |
| **`Wegiel Royal 30` Live Zero-Weld Benchmark** | `8/8 PASS` (`52/64` squares; far `r = 319 mm`, `-35.8 mm` short on `a8/h8`) | **`8/8 PASS` (`64/64` squares!)** — 6 crowded pieces `0.00 mm` neighbor shift + fallen `65 mm` King (`0.42 mm`, `0` shims) + **`a8` corner `r = 413.55 mm` roundtrip (`5.53 / 7.89 mm`, `R_zz = 1.0000` upright, `88.7%` `J2`, `0` hits)** | `64/64` | **FULL PARITY UNLOCKED** |
| **TRUE-`Ø272 mm` HF Mode A (`dx = 0 mm`, hot cont.)** | `43/45 (95.6%)` clear (`block 14/16, ring 25/25, tool 4/4`) | **`45/45 (100.0%)` clear** (`block 16/16, ring 25/25, tool 4/4`) | `45/45` | **`+2` (`100.0%`!)** |
| **TRUE-`Ø272 mm` HF Mode B (`dx = -80 mm`, hot cont.)** | `35/66 (53.0%)` clear (`block 16/18, eye 3/8, ring 1/25, tool 15/15`) | **`56/66 (84.8%)` clear** (`block 17/18, eye 5/8, ring 19/25, tool 15/15`) | `66/66` clear | **`+21` scenes (`+31.8` pts!)** |

---

## 3. Geometry Deltas vs `Concept C-Rev2.10` (`--variant c_rev211`)

- `L1_MM`: `140.0 mm → 165.0 mm` (`+25.0 mm`), `u_tie_x = 0.5 * L1_MM - 2.0 = 80.5 mm`, `u_idler_x = L1_MM - 44.0 = 121.0 mm`, `u_idler_z = 26.1 mm` (`+0.6 mm` to clear the shallower `165 mm` belt tangent), `u_sh_x1 = 111.5 mm`.
- `L2_MM`: `155.0 mm → 180.0 mm` (`+25.0 mm`), `f_sh_x0 = 50.5 mm` (`+2.5 mm` proximal trim to clear the elbow belt guard at `q3 = -115°`), `f_sh_x1 = 147.0 mm`, `J4` motor / saddle / bevel pinion / bevel drum guard shifted `+25.0 mm` along `+X`.
- **Zero changes** to `Ø272/Ø268 mm` base/turret saucer, `Pittman 14203 + PLG52 + SWB-01` motors/brakes, `J2/J3` base `3MGT-09` belts, `J4/J5/J6` wrist, or the `90×32 mm` 3-axis CNC split-palm captured-rack gripper (`[0.60, 69.60] mm` stroke).
- **Physical Bench Gates Still `OPEN` (`G2–G15`):** All results above are `SIM_SCREENING_ONLY`. Hardware `PL d` SLS/STO supervision (`G4/G9`), `3MGT` tooth-ratcheting E-stop bench verification (`G2/G3`), `65 °C` dome + `J6` thermal soaks (`G5/G10`), and Stage-1 Founder `HOLD` remain strictly enforced.
