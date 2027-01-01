# TX-101 Stage-2 `Concept C-Rev2.11` (`+25/+25 mm` Link Stretch) Trade Study

> **Date:** 2026-12-31 (`Wave 27`) · **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · `mjEQ_WELD = 0`
> **Baseline:** Signed-off Stage-2 [`Concept C-Rev2.10`](concept_c_rev2_panel_audit.md) (`L1 = 140.0 mm, L2 = 155.0 mm, R = 425.5 mm`, UNANIMOUS Round-10 `3/3 PASS`).
> **Candidate:** **`Concept C-Rev2.11`** (`L1 = 165.0 mm, L2 = 180.0 mm, R = 475.5 mm`, `+25 mm` per link; identical `Ø272/Ø268 mm` circular saucer, identical USMCA `Pittman 14203 + PLG52 + SWB-01` drives, identical `90×32 mm` 3-axis CNC open-front split-palm captured-rack gripper).

---

## 1. Recommendation (Preferred Choice)

- **Recommended Option:** **Promote `+25/+25 mm` (`L1 = 165.0 mm, L2 = 180.0 mm, R = 475.5 mm`) to `Concept C-Rev2.11` for Stage-2 full-metal CAD & blind 3-seat verification (`Wave 28`).**
- **Rationale:** The `Ø272 mm` circular saucer's `r_clear >= 145 mm` keep-out pushes full-size desktop workspaces (such as the `295 mm` `Wegiel Royal 30` wooden chess board and `-80 mm` open-bench HF tasks) `70–80 mm` further outward than legacy `SO-101`'s tiny `Ø112 mm` pedestal. Stretching only the two straight aluminum link rails + ABS clamshells by `+25 mm` each (`~$2` material delta, standard off-the-shelf `435-3MGT-15` / `432-3MGT-15` Gates elbow belt, zero saucer/motor/gripper redesign) simultaneously unlocks **`64/64 (100.0%)` `Wegiel Royal 30` coverage**, lifts TRUE-`Ø272 mm`-collision HF Mode A (`dx = 0`) to **`45/45 (100.0%)`**, and jumps Mode B (`dx = -80 mm`) by **`+21` scenes (`53.0% → 84.8%`)** — while keeping every thermal, brake, belt, balance, and ISO/TS 15066 `H3` skull safety gate comfortably inside limits.
- **Alternative (Keep `Concept C-Rev2.10` `140/155` unchanged):** Retains slightly higher `J2` thermal (`69.6%` vs `82.5%`) and `3MGT` working-tension (`1.92×` vs `1.62×`) margins, but leaves `Wegiel Royal 30` far corners `a8/h8` unreachable (`52/64`, `-35.8 mm` short) outside the `Ø272 mm` saucer.

---

## 2. Quantitative Head-to-Head Comparison (`500 g` Payload, `65 °C` Dome Ambient, `mjEQ_WELD = 0`)

| Metric | `Concept C-Rev2.10` (`140 / 155 mm`, Signed-Off) | `Concept C-Rev2.11` (`165 / 180 mm`, `+25/+25` Candidate) | Gate / Limit | Verdict |
| :--- | :---: | :---: | :---: | :---: |
| **Max Horizontal Reach (`R`)** | `425.5 mm` | **`475.5 mm`** (`+50.0 mm`) | — | `+11.8%` workspace |
| **Est. Moving-Link Mass Delta** | `1.3712 kg` | `~1.423 kg` (`+52 g`) | — | Negligible |
| **Coupled Coaxial `J2` Static (`500 g`)** | `3.216–3.276 N·m` (`69.6–70.9%`) | **`3.812 N·m` (`82.5%`)** | `<= 4.62 N·m` (`100%`) | **PASS** (`17.5%` hot margin) |
| **`J3` Static (`500 g` Horiz.)** | `2.591–2.633 N·m` (`58.0–58.9%`) | **`2.913 N·m` (`65.2%`)** | `<= 4.47 N·m` (`100%`) | **PASS** (`34.8%` hot margin) |
| **`J4` Static (`500 g` Horiz.)** | `0.882–0.907 N·m` (`78.1–80.2%`) | **`0.907 N·m` (`80.2%`)** | `<= 1.13 N·m` (`100%`) | **PASS** (unchanged) |
| **`J1` `90°` Slew (`500 g` Full Reach)** | `2.141 N·m` (`83.3%` @ `1.0 s`) | `2.628 N·m` (`102.3%` @ `1.0 s`) → **`2.17 N·m` (`84.5%` @ `1.10 s`)** | `<= 2.57 N·m` cont. | **PASS** (`1.10 s` slew cap) |
| **`SWB-01` Rear Brake FoS (`J2 / J3`)** | `3.30×–3.36× / 4.18×–4.25×` | **`2.83× / 3.78×`** | `>= 2.0×` | **PASS** |
| **Gates `3MGT` Steady Working FoS (`J2 9mm / J3b 9mm / J3e 15mm`)** | `1.89×–1.92× / 2.39×–2.43× / 2.39×–2.43×` | **`1.62× / 2.16× / 2.16×`** | `>= 1.5×` *(G2/G3 bench gate)* | **PASS** |
| **Elbow `3MGT-15` Pitch Length (`24T → 44T`)** | `382.7 mm` (`384-3MGT-15`) | **`432.6 mm`** (`432-3MGT-15` / `435-3MGT-15`) | Standard COTS | **PASS** |
| **Static Unclamped Balance (`500 g`)** | `+91.15 mm` inside `R=136 mm` | **`+84.58 mm`** inside `R=136 mm` | `> 0 mm` *(clamp req. for powered ops)* | **PASS** |
| **ISO/TS 15066 `H3` Skull (`0.15 m/s` SLS)** | `121.86 N` | **`121.86 N`** *(singularity upper bound invariant)* | `< 130 N` | **PASS** |
| **`Wegiel Royal 30` (`295 mm` @ `wood_near=145 mm`)** | `48/64` @ `35°`, `52/64` @ `45°` (`-35.8 mm` on `a8/h8`) | **`64/64 (100%)` @ `35°` (`+1.7/+8.7 mm`) & `45°` (`+14.2/+24.2 mm`)** | `64/64` | **FULL PARITY UNLOCKED** |
| **TRUE-`Ø272 mm` HF Mode A (`dx = 0 mm`, hot cont.)** | `43/45 (95.6%)` clear (`block 14/16, ring 25/25, tool 4/4`) | **`45/45 (100.0%)` clear** (`block 16/16, ring 25/25, tool 4/4`) | `45/45` | **`+2` (`100.0%`!)** |
| **TRUE-`Ø272 mm` HF Mode B (`dx = -80 mm`, hot cont.)** | `35/66 (53.0%)` clear (`block 16/18, eye 3/8, ring 1/25, tool 15/15`) | **`56/66 (84.8%)` clear** (`block 17/18, eye 5/8, ring 19/25, tool 15/15`) | `66/66` clear | **`+21` scenes (`+31.8` pts!)** |

---

## 3. Next Concrete Verification Steps (`Wave 28`)

1. Parameterize `L1_MM = 165.0`, `L2_MM = 180.0`, and `432-3MGT-15` elbow belt in a dedicated Stage-2 `Concept C-Rev2.11` CAD/physics verification branch (keeping `C-Rev2.10` baseline archived cleanly), re-run full `38,944+` B-Rep zero-clash checks and live MuJoCo `4.2.0` coupled physics (`EXACT JSON PARITY = True`, 3D-eigenvalue `H3` hand/pinch/skull, `3/3` zero-weld tasks + `8/8` Wegiel-30 tasks + `64/64` Wegiel-30 corner test).
2. Commission an independent blind 3-seat audit (`3/3 PASS`, `0 P0 / 0 P1`) before promoting `C-Rev2.11` over `C-Rev2.10`.
