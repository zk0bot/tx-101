# TX-101 Stage-2B `PLG52`-Compliant `A01` Upgrades (`A01-20T` & `A01-22T`) — Live 99-Solid OCCT & MuJoCo `4.2.0` Proof

> **Status:** `SIM_SCREENING_ONLY` · **Physical Gates:** `G2-G15 OPEN` · **`stage2_full_metal_ready = false`** · **`mjEQ_WELD = 0`** · **Frozen CAD Churn:** `0` lines · **Invariants:** **`6/6 PASS`**
> **Scope:** Full live 99-solid OpenCASCADE B-Rep (`4,851` zero-pose + `34,146` 9-pose ROM + `3` base ISO 13050 corners + `dome_lid` slot exposure) and exact-OCCT-inertial MuJoCo `4.2.0` proof of **`A01-20T`** (`20T/54T`, `384-3MGT-09`) and **`A01-22T`** (`22T/58T`, `393-3MGT-09`) resolving Wave 68's `PLG52` `18T` keyed-shaft blocker. Zero fabricated quotes; zero binary CAD blobs.

## 1. Executive Recommendation

- **PROMOTE A01-20T (143/198, c=28/40=0.70, b3=20T/54T w/ stock 384-3MGT-09 + 390-3MGT-15, J1=18/66 zero CD churn) as the PRIMARY post-PR #7 Stage-2B OCCT candidate: live 99-solid OCCT proves 0.0000 mm^3 across all 4,851 zero-pose + 34,146 9-pose ROM + 3 base corners (>=+1.07 mm guard clear, +2.50 mm dome_lid clear, 0.0000 mm^3 exposed slot, 129.80 mm max R / 1.59 mm rim wall), reuses the exact C-Rev2.11/J2 20T pinion SKU (76/99 = 76.8% unchanged solids; +1.55/+1.95 mm wall on stepped Ø10 keyed or Ø12 D-flat PLG52), and beats raw 18T/48T on every J3 metric (68.4%/68.4% exact J2/J3 balance, SWB-01 3.42x/3.6x, J3 base FoS 2.06x, dome heat 30.8 W, H3 265.58 <= 280 N, 64/64 Wegiel-30, 3/3 zero-weld). Retain A01-22T (22T/58T, 393-3MGT-09: also 0.0000 mm^3 live OCCT, 70.0% J3, base FoS 2.21x) as the verified fallback if G6 requires an unmodified Ø12 mm DIN 6885 4x1.8 keyed PLG52 shaft (noting J2's 20T pinion on PLG52 must share the same shaft interface policy).**
- **`J2`/`J3` Shaft-Interface Symmetry Note:** Both J2 and J3 use Pittman 14203 + PLG52 gearboxes. In C-Rev2.11 and A01-20T, both base pinions are 20T 3MGT (R_root = 7.95 mm), requiring either a stepped Ø10 mm keyed PLG52 output shaft (+1.55 mm wall, matching dome_study.py:409 outboard stanchion R=5.2 mm bore) or a Ø12 mm D-flat / keyless clamp hub (+1.95 mm wall). If G6 instead mandates unmodified Ø12 mm DIN 6885 4x1.8 keyed PLG52 shafts (R_key = 7.80 mm), both J3 (A01-22T 22T/58T) and J2 must step to >=22T pinions.

## 2. Live 99-Solid OCCT + MuJoCo `4.2.0` Side-by-Side Comparison

| Metric (500 g Rated Payload, `65 °C` Hot Caps) | `A01-20T` (`20T/54T`, **Recommended**) | `A01-22T` (`22T/58T`, `Ø12` Keyed Backup) |
| :--- | :---: | :---: |
| Stock Belts (`J3` Base / `J3` Elbow) | **`384-3MGT-09`** / `390-3MGT-15` | **`393-3MGT-09`** / `390-3MGT-15` |
| `J3` Base ISO 13050 Short+CD / Long-CD Slack | `+2.165 .. +3.364 mm` | `+1.927 .. +3.125 mm` |
| `J3` Base `Ø18 mm` Idler WC Travel & Pinion TIM | `2.928 mm` / **`9.86T`** | `3.063 mm` / **`10.77T`** |
| Pinion Tooth-Root Wall (`Ø10` Key / `Ø12` D-Flat / `Ø12` Key) | `+1.55 / +1.95 / +0.15 mm` | `+2.5 / +2.9 / +1.1 mm` |
| Live OCCT Solids, Mass & Unchanged vs `C-Rev2.11` | **`99/99`** (`10.3055 kg`), **`76/99` (`76.8%`)** | **`99/99`** (`10.3246 kg`), `75/99` (`75.8%`) |
| All-Pairs Zero (`4,851`) + 9-Pose ROM (`34,146`) + 3 Base Corners | **`0.0000 mm³`** (0 clashes) | **`0.0000 mm³`** (0 clashes) |
| `j3_belt_guard` `R_in/R_out`, Max `R` & Rim Wall | `29.9/31.7 mm`, `R=129.8 mm` (`1.59 mm` wall) | `31.8/33.6 mm`, `R=129.8 mm` (`1.59 mm` wall) |
| Min Guard Clear / `dome_lid` Clear / Exposed Slot | `+1.0669` / `+2.5000 mm` / `0.0000 mm³` | `+0.8524` / `+1.8886 mm` / `0.0000 mm³` |
| `q3 = -115°` Elbow Guard vs Stock `f_shell_hi` (`50.5 mm`) | **`+2.2217 mm`** | **`+2.2217 mm`** |
| Coupled `J2` / `J3` Hot Utilization (`65 °C` Caps) | **`68.4%` / `68.4%`** (`3.159` / `3.216 N·m`) | `68.4%` / `70.0%` (`3.159` / `3.216 N·m`) |
| `SWB-01` Rear Brake Static FoS (`J2 / J3`) | **`3.42× / 3.6×`** | `3.42× / 3.51×` |
| Gates `3MGT` Steady Working FoS (`J2 / J3b / J3e`) | **`1.96× / 2.06× / 1.78×`** (min `1.78×`) | `1.96× / 2.21× / 1.78×` (min `1.78×`) |
| Dome `I²R` Heat Budget (`G5` Soak Screening) | **`30.8 W`** (`-3.5 W` vs `34.3 W`) | `31.2 W` (`-3.1 W` vs `34.3 W`) |
| ISO/TS 15066 `H3` Unreduced (`<=280 N`) & All Zones | `265.58 N` (**PASS**) | `263.77 N` (**PASS**) |
| `Wegiel-30` `64/64` Sweep & `a8` (`413.55 mm` @ `40°`) | **`64/64` PASS** (`a8 0.0 mm`) | **`64/64` PASS** (`a8 0.0 mm`) |
| Zero-Weld 3-Task Rollout (`mjEQ_WELD = 0`, `0` hits) | **`3/3 PASS`** (`cube 0.58`, `pin 2.45`, `500g 97.29 mm`) | **`3/3 PASS`** (`cube 0.61`, `pin 2.44`, `500g 97.29 mm`) |
| ZVD / `2.5°` STO Firmware (`N_J3`, `K_θ,J3` Floor `BENCH_TBD`) | `N_J3 = 57.8571`, `K_θ >= 102.4 N·m/rad` | `N_J3 = 56.4935`, `K_θ >= 102.4 N·m/rad` |
