# TX-101 Stage-2B Candidate `A01` — Live OpenCASCADE B-Rep & MuJoCo `4.2.0` Feasibility Audit

> **Status:** `SIM_SCREENING_ONLY` · **Physical Gates:** `G2-G15 OPEN` · **`stage2_full_metal_ready = false`** · **`mjEQ_WELD = 0`** · **Frozen CAD Churn:** `0` lines · **Invariants:** **`9/9 PASS`**
> **Scope:** Non-destructive Stage-2B engineering audit of Pareto candidate **`A01`** (`L1=143.0/L2=198.0 mm`, `c=28T/40T=0.70`, `b3=18T/48T`, `J1=18T/66T`, `Ø272 mm`) vs frozen Round-11 R2 **`Concept C-Rev2.11`** (`161.3/182.0 mm`, `c=24T/44T`, `b3=20T/40T`, `426-3MGT-15`) and **`B03`** (`J1=18T/72T`). Zero fabricated distributor quotes; zero binary CAD blobs.

## 1. Executive Recommendation

- **RECOMMEND A01-family geometry (143/198, c=28/40=0.70, 390-3MGT-15, J1=18/66 zero CD churn) as the preferred post-PR #7 Stage-2B OCCT rebuild over B03, WITH ONE MANDATORY BASE-PINION UPGRADE: raw b3=18T/48T is BLOCKED on a standard Ø12 mm keyed PLG52 output shaft (18T R_root=6.99 mm vs R_key=7.80 mm -> -0.81 mm tooth-root breakthrough), so step the J3 base stage up to A01-20T (20T/54T, 384-3MGT-09: zero extra pinion SKU on Ø10 keyed/Ø12 D-flat, 68.4%/68.4% balance, SWB 3.60x, base FoS 2.06x) or A01-22T (22T/58T, 393-3MGT-09: +1.10 mm wall over unmodified Ø12 DIN 6885 keyway). Live 99-solid OCCT + MuJoCo 4.2.0 proves -13.9 pts J2 hot torque (82.3% -> 68.4%), balanced J2/J3 (68.4%/69.2%), -3.3 W I^2*R dome heat (34.3 -> 31.0 W), +9.2% min 3MGT working FoS (1.63x -> 1.78x), 36.8% less elbow idler slot travel (5.641 -> 3.566 mm) & 5.76 mm lower blister clearing stock f_sh_x0=50.5 mm at q3=-115 deg (+2.2217 mm), 0.0000 mm^3 across all 4851 zero-pose + 34146 ROM + 3 base & 3 elbow ISO 13050 corners, 64/64 Wegiel-30 grasp+transit + 3/3 zero-weld tasks, and 75/99 (75.8%) unchanged solids — with honest trade-offs: +15.77 N higher H3 unreduced (264.62 <= 280 N) and tighter G2/G3 elbow stiffness floor K_theta,J3 >= 102.4 N*m/rad (vs 94.1).**

## 2. Side-by-Side Live OCCT + MuJoCo `4.2.0` Comparison (`C-Rev2.11` vs `A01`)

| Metric (500 g Rated Payload, `65 °C` Hot Caps) | Frozen `C-Rev2.11` Anchor | Stage-2B `A01` (Live OCCT + MuJoCo) | Delta / Verdict |
| :--- | :---: | :---: | :--- |
| Link Lengths `L1 / L2` & Full Reach `R` | `161.3 / 182.0 mm` (`R=473.8 mm`) | **`143.0 / 198.0 mm`** (`R=471.5 mm`) | `-2.3 mm` reach (`64/64` grasp+transit, `a8` `r=413.55 mm` @ `40°` tilt IK err `0.0 mm`) |
| Coaxial Ratio `c` & Total `J3` Reduction `N_J3` | `24/44 = 0.5455` (`N_J3=55.0`) | **`28/40 = 0.7000`** (`N_J3=57.1429`) | Balanced coupled torque split |
| Live OCCT B-Rep Solids & Total Mass | `99/99` (`10.244 kg`) | **`99/99`** (`10.2821 kg`, `0.0000 mm³`) | `+38.1 g`; `75/99` (`75.8%`) unchanged |
| Coupled `J2` Hot Utilization (`4.62 N·m` cap) | `82.3%` (`3.801 N·m`) | **`68.4%`** (`3.159 N·m`) | **`-13.9 pts`** major thermal/torque win |
| Coupled `J3` Hot Utilization (`4.47` vs `4.645 N·m` cap) | `66.1%` (`2.954 N·m`) | **`69.2%`** (`3.216 N·m`) | Perfectly balanced with `J2` |
| `SWB-01` Rear Brake Static FoS (`J2 / J3`) | `2.84× / 3.72×` | **`3.42× / 3.55×`** | Higher min brake FoS (`+0.58×` on `J2`) |
| Min Gates `3MGT` Steady Working FoS | `1.63×` (`J2 9 mm`) | **`1.78×`** (`J2 1.96×`, `J3b 1.83×`, `J3e 1.78×`) | **`+9.2%`** min working FoS |
| Dome `I²R` Heat Budget Screening (`G5` Soak) | `34.3 W` | **`31.0 W`** | **`-3.3 W`** lower dome copper loss |
| ISO/TS 15066 `H3` Non-Singular Unreduced (`<=280 N`) | `248.85 N` | `264.62 N` *(hand `84.85`, pinch `100.34`, head `121.86 N`)* | Honest trade-off: `+15.77 N` (still `< 280 N`) |
| Elbow Belt & ISO 13050 WC Idler Slot Travel | `426-3MGT-15` (`5.641 mm` travel) | **`390-3MGT-15`** (`3.566 mm` travel) | **`-36.8%` travel**, blister `5.76 mm` lower |
| `q3 = -115°` Guard vs Stock `f_shell_hi` (`50.5 mm`) | Clashed `95.39 mm³` (needed `54.0 mm` trim) | **`+2.2217 mm`** 3D clear (`0.0000 mm³`) | Clears unmodified `f_sh_x0 = 50.5 mm`! |
| Zero-Weld 3-Task Rollout (`mjEQ_WELD = 0`) | `3/3 PASS` (`0` illegal hits) | **`3/3 PASS`** (`cube 0.62 mm`, `pin 2.44 mm`, `500 g 97.29 mm`, `0` hits) | Full manipulation parity verified |

## 3. Critical Packaging Findings & Mechanical Traps Caught

1. **HARD `PLG52` OUTPUT-SHAFT BLOCKER ON RAW `b3 = 18T/48T` — Upgrade to `A01-20T` (`20T/54T`) or `A01-22T` (`22T/58T`):**
   - Real `18T 3MGT` tooth-root diameter is only **`Ø13.99 mm`** (`R_root = 6.99 mm`). On a standard `PLG52` `Ø12.0 mm` output shaft with DIN 6885 `4×1.8 mm` keyway (`R_key = 7.80 mm`), the keyway cuts **`-0.81 mm` directly through the tooth roots** (even a stepped `Ø10 mm` keyed shaft leaves only `+0.59 mm` steel ligament).
   - **Resolution:** Do NOT release raw b3=18T/48T on a standard Ø12 mm keyed PLG52 output shaft (keyway breaks through tooth roots by -0.81 mm). Adopt A01-20T (20T/54T, 384-3MGT-09: matches J2/C-Rev2.11 20T pinion SKU on stepped Ø10 mm keyed or Ø12 mm D-flat shaft, 68.4%/68.4% J2/J3 balance, SWB 3.60x, base FoS 2.06x) OR A01-22T (22T/58T, 393-3MGT-09: clears unmodified Ø12 mm DIN 6885 4x1.8 keyed PLG52 with +1.10 mm wall, 70.0% J3, SWB 3.51x, base FoS 2.21x).

| Base-Stage Candidate (`c = 28T/40T`, `143/198 mm`) | Stock Belt (ISO 13050 Short+CD) | `N_J3` | `J3` Hot % | `SWB-01` `J3` | `J3` Base FoS | `PLG52` Shaft Feasibility |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **`18T/48T` (`A01_raw_18T_48T`)** | `372-3MGT-09` (`+2.60 mm`) | `57.14` | `69.2%` | `3.55×` | `1.83×` | BLOCKED_ON_STD_12MM_KEYED_PLG52 (keyway cuts -0.81 mm through tooth roots; requires custom OEM integral-pinion or <=8 mm shaft) |
| **`20T/54T` (`A01_20T_54T`)** | `384-3MGT-09` (`+2.17 mm`) | `57.86` | `68.4%` | `3.6×` | `2.06×` | VIABLE_ON_10MM_KEYED_OR_12MM_D_FLAT (same 20T pinion SKU as J2 & C-Rev2.11; +1.55/+1.95 mm wall) |
| **`22T/58T` (`A01_22T_58T`)** | `393-3MGT-09` (`+1.93 mm`) | `56.49` | `70.0%` | `3.51×` | `2.21×` | VIABLE_ON_UNMODIFIED_12MM_KEYED_PLG52 (+1.10 mm wall over DIN 6885 4x1.8 keyway; still 6.7 mm smaller than J2 72T) |
| **`24T/60T` (`A01_24T_60T`)** | `399-3MGT-09` (`+1.93 mm`) | `53.57` | `73.9%` | `3.33×` | `2.29×` | VIABLE_ON_UNMODIFIED_12MM_KEYED_PLG52 (+2.06 mm wall over DIN 6885 4x1.8 keyway) |

2. **`J3` Base Belt (`b3 = 18T -> 48T` at `C_base = 134.134 mm`) — `369-3MGT-09` FALSIFIED, `372-3MGT-09` MANDATORY:**
   - Exact open pitch is **`368.7996 mm`**. Stock `369-3MGT-09` (`+0.200 mm` nom) goes **`-0.399 mm` UNMOUNTABLE** at the ISO 13050 `-0.50 mm` short-belt + `+0.05 mm` CD corner.
   - Stock **`372-3MGT-09`** (`+3.2 mm` nom, `+2.601..+3.8 mm` WC) tensions cleanly with a Gates-compliant **`Ø18.0 mm` smooth flat backside roller** at `xi = 67.0 mm` (turret `X = 33.56, Z = 156.79 mm`, WC travel **`2.723 mm`**, bottom-span clear `+13.76 mm`, `18T` deflected TIM **`9.01T >> 6T`**). Expanded `j3_belt_guard` (`R_in = 27.0 / R_out = 28.8 mm` over `48T`, raised stem ceiling) clears ALL `3` ISO 13050 base corners with `0.0000 mm³` interference (roller blister `R = 121.56 mm`; post-clip outer guard max vertex `R = 129.8 <= 129.8 mm`, inner cavity max `R = 128.21 mm`, min rim-corner wall `1.59 mm`).
3. **`J3` Elbow Belt (`c = 28T -> 40T` at `L1 = 143.0 mm`, `390-3MGT-15`) — Cleaner Tensioning & Zero Forearm Shell Trim:**
   - Open pitch **`388.2296 mm`** (`+1.77 mm` nom, `+1.17..+2.37 mm` WC) puts the `Ø18.0 mm` backside roller at `xi = 95.0 mm, z_nom = 16.629 mm` (`WC [15.002..18.568] mm`, **`3.566 mm`** travel vs `C-Rev2.11`'s `5.641 mm`, `28T` TIM **`14.13T >> 6T`**).
   - Live OCCT verifies **`0.0000 mm³`** across all `4851` zero-pose pairs, all `34146` 9-pose ROM pairs, all `3` base & `3` elbow ISO 13050 belt tolerance corners, with **`+2.2217 mm`** 3D clearance to stock `fore.f_shell_hi` (`f_sh_x0 = 50.5 mm`) at `q3 = -115°` and **`6.68×`** forearm Vierendeel stiffness gain (`f_cross_tie` at `X = 68.0 mm`, max unbraced spine `60.0 mm`).
4. **ZVD & `2.5°` STO Coaxial Slip Observer Firmware Impact (`BENCH_TBD`):**
   - A01's 40T elbow pulley + 143 mm span scales passive belt torsional stiffness by 0.932x while raising worst-case 500 g J3 torque to 3.216 N*m, lifting the empirical G2/G3 STO stiffness floor from 94.1 to 102.4 N*m/rad (+8.8% tighter; empirical K_theta remains BENCH_TBD in G2/G3; firmware r3 equation must update c=0.70, N_J3=57.1429).
   - `1-tooth` elbow jump angle increases from `8.18°` (`44T`) to **`9.0°`** (`40T`) — even easier to trip the `2.5°` STO observer.
5. **Complete `99/99` Part Churn (`A01` vs `B03`):**
   - **`75/99` (`75.8%`) UNCHANGED** (`base` `12/12 (ZERO J1 CD churn vs B03's +4.5 mm J1 18T/72T CD shift)`, `wrist/gripper` `24/24 (ZERO wrist/gripper churn)`) and **`24/99`** modified/repositioned (`4` turret, `10` upper, `10` fore).
   - **Why `A01` beats `B03`:** Candidate B03 (J1=18T/72T = 90T at m=1.5) shifts J1 center distance by +4.5 mm (63.0 -> 67.5 mm), forcing rework on base_plate, j1_cradle, j1_vert_brg_tower, j1_spur_66t->72t, and spindle clearances for negligible dynamic benefit because ISO/TS 15066 0.40 m/s SLS already caps J1 slew at >=2.80 s cubic.
