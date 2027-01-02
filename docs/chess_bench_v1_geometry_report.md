# Chess Bench v1 — TX-101 & SO-101 Geometry, Seam Tolerance & Storage Report

> **Status:** `SIM_SCREENING_ONLY` — **`SCREENING_TOOL_ONLY` per Founder Panel #172 Ruling (`2026-12-30 08:26 CT`)!** The **formal reference set** for `CHESS-RSI-1` (harness, NOT product claim) and TX-101 parity tracking is the **wooden Wegiel Royal 30 (`30.0 mm` nominal / `30.10 mm` encoder-FK)** — see [`challenging_tasks_benchmark.md`](challenging_tasks_benchmark.md) and [`simulation/wegiel30_full_set_parity_results.json`](../simulation/wegiel30_full_set_parity_results.json). Physical gates `G2–G15` remain `OPEN` · **`HOLD_PRE_PO`**.
> **Work order:** `20261228-1648-COMMISSION-CHESS-BENCH-V1-FULL-TASK-CERTIFICATION`.
> **Reproduce:** `python software/tx101_chess_bench_v1_audit.py --json-out /tmp/chess_bench_v1_audit.json` · `pytest software/test_tx101_chess_bench_v1_audit.py -q`.

---

## 1. Adjacent-Piece Clearance (`190.4 mm` Active Grid · `23.8 mm` Squares)

| Variant | Collar (`mm`) | Jaw-Axis Gap (`mm`) | Per-Side Blade Margin (`mm`) | Diag/Corner Margin (`mm`) | Crowded-Rank Verdict |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **TX-101 `12 mm` slim @ `45°`** *(nom `5.0 mm`)* | `14 / 16 / 18` | `19.66 / 17.66 / 15.66` | `14.66 / 12.66 / 10.66` | `4.86 / 3.49 / 2.19` | **`PASS` (all 3)** |
| **TX-101 `12 mm` slim @ `45°`** *(VHB `5.8 mm`)* | `14 / 16 / 18` | `19.66 / 17.66 / 15.66` | `13.86 / 11.86 / 9.86` | `4.55 / 3.24 / 2.02` | **`PASS` (all 3)** |
| **SO-101 std jaw (`~20 × 7 mm` est.) @ `0°`** | `14` | `9.80` | `+2.80` | `+6.80` | `PASS` |
| **SO-101 std jaw (`~20 × 7 mm` est.) @ `0°`** | **`16`** | `7.80` | **`+0.80`** *(tight)* | `+5.80` | **`FAIL`** (`< 1.0 mm`) |
| **SO-101 std jaw (`~20 × 7 mm` est.) @ `0°`** | **`18`** | `5.80` | **`-1.20`** *(collision)* | `+4.80` | **`FAIL`** (interferes) |
| **SO-101 std jaw (`~20 × 7 mm` est.) @ `45°`** | `14 / 16 / 18` | `19.66 / 17.66 / 15.66` | `12.66 / 10.66 / 8.66` | **`+0.39 / -0.93 / -2.12`** | **`FAIL` (all 3)** |

- **Takeaway for v1 piece spec:** Keep grasp collars **`14–16 mm`** (`14 mm` ideal for SO-101 `@ 0°` parity; TX-101 `12 mm @ 45°` clears even `18 mm` + worst-case `5.8 mm` VHB tape by `+2.02 mm`).

---

## 2. 64-Square (`a1..h8`), Side Capture Tray & Rank `4↔5` Seam Reach Sweep

Strict vertical top-down `J4` reach (`grasp_z = 28 mm`, `carry_z = 82 mm` clearing `52 mm` king by `+18 mm`, `J2 = (38.8, 62.4) mm`, `pad_below_j4 = 123.7 mm`):

| Arm | Board Center `cx` (`mm`) | Board Pass | Min Margin (`mm`) | Side Trays (`±121.2 mm`) | Rank `4↔5` Seam Carry | Failing Squares |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **TX-101 Rev 3.3f** (`140/155`) | **`180`** | **`64/64`** | `+41.4` | **`8/8`** | `PASS` (`+93.8 mm`) | none |
| **TX-101 Rev 3.3f** (`140/155`) | **`200`** | **`64/64`** | `+23.4` | **`8/8`** | `PASS` (`+79.3 mm`) | none |
| **TX-101 Rev 3.3f** (`140/155`) | `220` | **`64/64`** | `+5.2` | `6/8` | `PASS` (`+64.0 mm`) | far tray corners |
| **TX-101 Rev 3.3f** (`140/155`) | `240` | `56/64` | `-13.3` | `6/8` | `PASS` (`+48.0 mm`) | `a8..h8` |
| **SO-101 URDF ref** (`116/135`) | `180` | `62/64` | `-2.6` | `6/8` | `PASS` (`+49.8 mm`) | **`a8`, `h8`** (`-2.6 mm`) |
| **SO-101 URDF ref** (`116/135`) | `200` | `56/64` | `-20.6` | `6/8` | `PASS` (`+35.3 mm`) | **`a8..h8`** (`-20.6 mm` max) |
| **SO-101 URDF ref** (`116/135`) | `220` | `48/64` | `-38.8` | `6/8` | `PASS` (`+20.0 mm`) | `7th & 8th` ranks |
| **SO-101 URDF ref** (`116/135`) | `240` | `40/64` | `-57.3` | `4/8` | `PASS` (`+4.0 mm`) | `6th–8th` ranks |

- **Critical flag for panel review:** SO-101 requires **`cx ≤ 177 mm`** (`+0.1 mm` limit; **`170–175 mm`** recommended for `+1.9..+6.3 mm` margin; `62/64` at `180 mm` where `a8/h8 = -2.6 mm`) OR slight non-vertical `J4` tilt on `a8/h8` to cover all `64/64` squares (note: outer side-tray corners remain `6/8` on SO-101 at `±121.2 mm`, so place capture trays on ranks `1–6` or closer along X); TX-101 Rev 3.3f clears **`64/64` + `8/8` trays comfortably up to `cx = 200 mm`** (`+23.4 mm` margin).

---

## 3. Hinge / Seam Tolerance Budget (`MuJoCo 4.2.0` · Zero-Weld)

Two-half folding board split across `rank 4↔5`, step height `Δz ∈ [0.0..3.0] mm`, gap `Δg ∈ [0.0..4.0] mm`, `1.2 s` free settle (`PASS`: tilt `≤ 5.0°`; `TILT_WARN`: `5–15°`; `TIP_OVER`: `> 15°`):

| Piece (`H`, `Ø_base`, `mass`, `z_cg`) | Max Flat Gap (`Δz = 0`) | Max Step **Straddling** Seam (`≤ 5.0°`) | `TILT_WARN` Onset (`Δz`) | `TIP_OVER` Onset (`Δz`, `Δg ≤ 2 mm`) | Edge-Offset Step (`PASS`) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **King** (`52 mm`, `20 mm`, `25 g`, `0.28 H`) | **`4.0 mm`** (`0.02°`) | **`1.0 mm`** (`4.69°` @ `Δg=4`; `0.5 mm` = `2.69°` @ `Δg=0`) | `1.0 mm` (`5.25°`) | **`3.0 mm`** (`15.0°–16.4°`) | `3.0 mm` (`0.33°`) |
| **Pawn** (`28 mm`, `18 mm`, `18 g`, `0.30 H`) | **`4.0 mm`** (`0.02°`) | **`0.8 mm`** *(recommended `≤ 0.5 mm` = `2.95°`)* | `1.0 mm` (`5.73°`) | **`3.0 mm`** (`16.0°–17.4°`) | `3.0 mm` (`0.33°`) |

- **Recommended `twin v1` & M1 board-path gate spec:** **`Δz ≤ 0.5 mm` target (`≤ 0.8 mm` hard max)**, **`Δg ≤ 2.0 mm` target (`≤ 4.0 mm` stability ceiling)** across the rank `4↔5` hinge line.

---

## 4. Folded-Storage Envelope (Prusa MK4S `250 × 210 × 220 mm` Bed)

- **Active playing grid:** `190.4 × 190.4 mm` (`8 × 23.8 mm`).
- **Recommended unfolded outer size (flat 36-piece storage):** **`206.4 × 216.8 mm`** (`8.0 mm` border on X, `13.2 mm` on Y — **adds zero X reach!**).
- **Folded book dimensions:** **`103.2 × 216.8 × 53.6 mm`** (`26.8 mm`/half = `2.4 mm` floor + `20 mm` Ø piece + `2.0 mm` lid foam + `2.4 mm` play top).
- **Non-stacking flat compartments (`40` slots total ≥ `32 + 4` spares!):**
  - **Half A (`99.2 × 212.8 mm` inner):** `24` slots (`4 cols × [5 rows ≤ 30 mm pawns/spares + 1 row ≤ 42 mm rooks]`, `200.0 mm` used).
  - **Half B (`99.2 × 212.8 mm` inner):** `16` slots (`4 cols × [3 rows ≤ 54 mm K/Q/B/N + 1 row ≤ 42 mm N/spares]`, `208.8 mm` used).
- **Prusa MK4S flat-bed fit:** **`PASS`** (`103.2 ≤ 210 mm`, `216.8 ≤ 250 mm`).
- **Standing-upright alternative:** `113.6 mm` folded thickness (**rejected** — `2.1×` bulkier).
- **Reach-envelope conflict check:** Self-contained flat storage does **not** widen the X reach axis (`190.4 mm` active, `206.4 mm` outer). However, **SO-101's tight `a8/h8` reach (`cx ≤ 177 mm` for strict vertical `64/64`) and outer capture-tray corners (`6/8` at `±121.2 mm`)** are flagged for the panel regardless of storage.

---

## 5. Stage-2 `Concept C-Rev2.10` Chess Parity & `+25/+25 mm` Reach Trade-Off (`Wave 26`, `SIM_SCREENING_ONLY`)

Evaluated signed-off Stage-2 **`Concept C-Rev2.10`** (`Ø272 mm` saucer keep-out `wood_near = 145 mm`, `J2_Z = 216.0 mm`, `L1 = 140.0`, `L2 = 155.0`, `pad_below_j4 = 130.5 mm`, `425.5 mm` max reach, stock `14.0 × 6.4 mm` `2×M2` Z-lap blades, `[0.60, 69.60] mm` jaw stroke) across BOTH kinematic 64-square envelopes (`software/tx101_chess_bench_v1_audit.py`) and live MuJoCo `4.2.0` zero-weld manipulation (`simulation/tx101_concept_c_rev210_wegiel30_parity.py` -> [`simulation/concept_c_rev210_wegiel30_parity_results.json`](../simulation/concept_c_rev210_wegiel30_parity_results.json)):

- **Stock `14.0 × 6.4 mm` Z-Lap Blades Clear Crowded Ranks Out-of-the-Box (No Slim Swap Required):**
  - **`Wegiel Royal 30` (`30.0 mm` sq, `12 / 15 / 18 mm` necks):** PASS at **BOTH `0°`** (`+5.60..+11.60 mm` blade margin) **AND `45°`** (`+18.03..+24.03 mm` blade margin, `+6.36..+10.72 mm` neighbor corner margin).
  - **`Chess Bench v1` (`23.8 mm` sq, `14 / 16 / 18 mm` necks):** PASS all 3 at **`45°`** (`+9.26..+13.26 mm` blade margin, `+0.93..+3.41 mm` neighbor corner margin).
- **Live MuJoCo `4.2.0` 8-Task Wegiel Royal 30 Zero-Weld Benchmark (`mjEQ_WELD = 0`, TRUE `Ø272/Ø268 mm` saucer collision, exact hot `65 °C` continuous torque caps `±2.57/4.62/4.47/1.13/0.45/0.60 N·m`):** **`8 / 8 PASS`**, **`0` saucer hits**, **`0.00 mm` max neighbor shift** across all 6 crowded-rank pieces (`pawn 2.06 mm`, `rook 3.25 mm`, `knight 3.25 mm`, `bishop 3.27 mm`, `queen 3.27 mm`, `king 3.29 mm`), **fallen `65.0 mm` King grasped lengthwise inside native `69.60 mm` stroke (`2.32 mm` err, `0` shims!)**, and `16°`-tilted far square (`r = 319 mm`) → open-bench capture zone (`r = 196 mm`, `+60 mm` clear of saucer, `5.06 mm` err, max `J2 = 87.6%` hot continuous).
- **Honest 64-Square Board Reach Trade-Off (`wood_near = 145 mm` to clear `Ø272 mm` saucer):**

| Stage-2 Configuration (`wood_near = 145 mm`, `J2_Z = 216 mm`) | `Chess Bench v1` (`206.4 mm`, `cx=248.2 mm`) | `Wegiel Royal 30` (`295 mm`, `cx=292.5 mm`) `<=35°` | `Wegiel Royal 30` `<=45°` | Est. `500 g` Horiz. `J2` Hot Util. |
| :--- | :---: | :---: | :---: | :---: |
| **`Concept C-Rev2.10` stock (`L1=140, L2=155, R=425.5 mm`)** | **`64/64` (`+16.0 mm` @ `35°`)** | `48/64` (`-48.3 mm`) | `52/64` (`-35.8 mm` on `a8/h8`) | `69.6%` (verified) |
| **`Concept C-Rev2.11` Pareto extended-reach (`L1=161.3, L2=182.0, R=473.8 mm`, primary `426-3MGT-15`, UNANIMOUS Round-11 R2 `3/3 PASS`)** | **`64/64` (`+64.3 mm` @ `35°`)** | `62/64` (`-0.01 mm` @ `35°`) · **`64/64` @ `40°`** | **`64/64` (`+12.5 mm` grasp / `+22.5 mm` transit)** | **`82.3%`** *(live OCCT + MuJoCo verified)* |

- **Engineering Takeaway:** Stock `Concept C-Rev2.10` (`425.5 mm` reach) covers **`64/64` of `Chess Bench v1`** and passes **`8/8` live Wegiel-30 piece primitives**, while full `64/64` corner-to-corner `Wegiel Royal 30` coverage outside the `Ø272 mm` saucer (`r_a8/h8 = 411.1 mm`; tested conservatively at `r = 413.55 mm` roundtrip in [`concept_c_rev211_wegiel30_parity_results.json`](../simulation/concept_c_rev211_wegiel30_parity_results.json)) is unlocked by **`Concept C-Rev2.11` (`L1 = 161.3, L2 = 182.0 mm, R = 473.8 mm`)** — **UNANIMOUS Round-11 R2 `3/3 PASS` (`0 P0`)** ([`concept_c_rev2_stretch_trade_study.md`](concept_c_rev2_stretch_trade_study.md)).
