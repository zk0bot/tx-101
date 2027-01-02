# TX-101 Stage-2 `Concept C-Rev2.11` — First-Article Subassembly Tolerance Stack-Up & Fit-Sensitivity Audit

> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **Stage-1 Bench Order:** `GO_STAGE1_BENCH_ONLY` *(Founder `HOLD`, zero spend)* · **Zero Fabricated Quotes**
> **Deterministic Verification (`16` Total Chains = `15` Linear + `1` Nonlinear):** **`13` PASS** + **`3` `G6_CAD_ACTION_REQUIRED`** pre-machining findings against the frozen Round-11 R2 CAD baseline · `8/8` automated invariants PASS (`13/13` live CAD/RFQ/Kit cross-file checks).
> **Primary Anchors:** [`cad/tx101_concept_c_rev2_dome_study.py`](../cad/tx101_concept_c_rev2_dome_study.py), [`docs/concept_c_rev211_rfq_pack.json`](concept_c_rev211_rfq_pack.json), [`docs/concept_c_rev211_hardware_kit.json`](concept_c_rev211_hardware_kit.json), ISO 286-2 (`H7`/`js6`/`m6`), ISO 492 (Normal bearing class), ISO 13050 (`±0.50 mm` belt length), ISO 13857 Table 4.

---

## 1. Linear Radial & Axial Stack-Up Summary (`15` Linear Chains: `13` PASS, `2` `G6_CAD_ACTION_REQUIRED`)

| Stack ID | Subsystem | Mean (mm) | RSS Range (mm) | Worst-Case Range (mm) | Required Bound (mm) | Verdict | Key G6 Finding |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `S1A_J1_6810_OUTER_RADIAL_FIT` | J1 Base Spindle (6810-2RS) | `+0.0215` | `+0.0052 .. +0.0378` | `+0.0000 .. +0.0430` | `0.0 .. 0.05` | **PASS** | PASS (WC 0.000..+0.043 mm): textbook stationary-outer-ring H7 slip fit; zero bore distortion. |
| `S1B_J1_6810_INNER_RADIAL_FIT` | J1 Base Spindle (6810-2RS) | `-0.0060` | `-0.0160 .. +0.0040` | `-0.0200 .. +0.0080` | `-0.025 .. 0.015` | **PASS** | PASS (WC -0.020..+0.008 mm): textbook rotating-inner-ring js6 light transition fit. |
| `S1C_J1_SPINDLE_BASEPLATE_AXIAL_GAP` | J1 Base Spindle (6810-2RS) | `+1.9400` | `+1.8473 .. +2.0327` | `+1.7800 .. +2.1000` | `1.0 .. 3.0` | **PASS** | PASS (WC +1.78..+2.10 mm): real axial loop (brg_housing seat -> 6810-2RS width -> spindle skirt); 17.00 mm inner shoulder + 2x 7.0 mm seats fit cleanly inside 37.0 mm housing. |
| `S2A_J3_6804_OUTER_RADIAL_FIT` | J3 Elbow Coaxial (6804-2RS) | `+0.0180` | `+0.0043 .. +0.0317` | `+0.0000 .. +0.0360` | `0.0 .. 0.045` | **PASS** | PASS (WC 0.000..+0.036 mm): zero outer-ring crush in 7.20 mm 6061 boss. |
| `S2B_J3_6804_INNER_RADIAL_FIT` | J3 Elbow Coaxial (6804-2RS) | `-0.0050` | `-0.0132 .. +0.0032` | `-0.0165 .. +0.0065` | `-0.02 .. 0.012` | **PASS** | PASS (WC -0.0165..+0.0065 mm): textbook js6 light transition fit on hollow coaxial sleeve. |
| `S2C_J3_6804_TO_24T_PULLEY_AXIAL_GAP` | J3 Elbow Coaxial (6804-2RS) | `+0.3100` | `+0.2046 .. +0.4154` | `+0.1000 .. +0.5200` | `0.1 .. 0.6` | **PASS** | PASS (WC +0.10..+0.52 mm): zero pulley-to-outer-ring rub even if 7.00 mm bearing floats +0.10 mm toward +Y inside 7.20 mm boss; optional 0.20 mm inner-race shim at G6. |
| `S4A_J6_F684ZZ_RADIAL_POCKET_FIT` | J6 Gearbox & Split Palm (F684ZZ / MR74ZZ) | `+0.0115` | `+0.0030 .. +0.0200` | `+0.0000 .. +0.0230` | `0.0 .. 0.03` | **PASS** | PASS (WC 0.000..+0.023 mm): textbook H7 slip fit in 6061 j6_gear_base (3x opposing POM seats use -0.025..-0.005 mm light Delrin interference for MR74ZZ per S4B_2). |
| `S4B_1_J6_F684ZZ_WRIST_FLANGE_CLEARANCE` | J6 Gearbox & Split Palm (F684ZZ / MR74ZZ) | `-0.9750` | `-1.0309 .. -0.9191` | `-1.0500 .. -0.9000` | `0.1 .. 1.0` | **`G6_CAD_ACTION_REQUIRED`** | G6_CAD_ACTION_REQUIRED (frozen Rev2.11 WC -1.0500..-0.9000 mm CLASH into solid wrist_flange + blind shaft start X=66.00 gives only 0.90 mm engagement): Mandatory pre-machining G6 revision -> cut 2x Ø11.50 +/-0.10 x 1.25 +/-0.05 mm relief counterbores on wrist_flange +X face at Z=0.0 (closed circular) & Z=13.6 mm (intentional clean open-rim C-relief breaking R=19.00 mm OD by 0.35-0.40 mm to avoid fragile CNC burr lip; 3.15 mm solid 6061 web remaining; yields +0.20..+0.35 mm WC flange clearance) + extend 3x J6 shafts to X=63.00 mm (97.5% bore engagement, +0.35 mm clear of X=62.65 floor) with 0.30 mm inner-race thrust washers between gears and bearings (zero -X E-clip inside 0.25 mm counterbore gap). |
| `S4B_2_J6_F684ZZ_GRIP_BODY_REAR_CLEARANCE` | J6 Gearbox & Split Palm (F684ZZ / MR74ZZ) | `-2.5250` | `-2.5862 .. -2.4638` | `-2.6250 .. -2.4250` | `0.2 .. 3.0` | **`G6_CAD_ACTION_REQUIRED`** | G6_CAD_ACTION_REQUIRED (frozen Rev2.11 WC -2.6250..-2.4250 mm CLASH at Z=13.6 vs j6_bevel_cap; wider 4.00 mm unflanged 684ZZ also lacks axial retention in 3.20/3.50 mm POM walls and clashes 1.957 mm3 when j6_bevel_cap bolts flush): Mandatory pre-machining G6 revision -> switch the 3x opposing grip_body_rear seats to catalog shielded MR74ZZ (Ø4xØ7x2.50 mm, Cr=255-310 N / C0r=107-115 N >7.5x stall FoS) seated in blind stepped Ø6.985 +/-0.010 x 2.50 +0.05/-0.00 mm light Delrin/POM press-fit pockets (-0.025..-0.005 mm DuPont Delrin interference) from -X datum face with Ø5.20 mm clearance bore behind (integral 0.70 mm Z=0 / 1.00 mm Z=13.6,28.0 solid +X POM shoulder; flush-bolted clearances +0.30 mm gears [>=+0.20 mm WC], +1.00 mm j6_bevel_cap [+0.72 mm WC], +1.80 mm rack_l_track web, +2.20 mm 14T pinion) + extend j6_transfer_gear shaft to X=75.70 mm (100% 2.50 mm bore engagement, 0.60 mm inside blind POM rear_ear wall). |
| `S4C_J6_RACK_AXIAL_GUIDANCE_CLEARANCE` | J6 Gearbox & Split Palm (F684ZZ) | `+0.2500` | `+0.2076 .. +0.2924` | `+0.1900 .. +0.3100` | `0.15 .. 0.35` | **PASS** | PASS (WC +0.19..+0.31 mm): anchored to CMM-06 & CMM-09 (finish-grind rack 5.975 +/-0.020 mm pre-anodize -> 6.00 +/-0.03 mm post-hardcoat). |
| `S4D_J6_ISO13857_SLOT_PINION_DEPTH` | J6 Gearbox & Split Palm (F684ZZ) | `+14.3000` | `+14.2417 .. +14.3583` | `+14.2200 .. +14.3800` | `14.0 .. 15.0` | **PASS** | PASS (WC 14.22..14.38 mm): 7.11x ISO 13857 Table 4 2.0 mm minimum at worst-case minus corner; zero CAD-gap double-counting. |
| `S4E_J6_F684ZZ_INNER_SHAFT_FIT` | J6 Gearbox & Split Palm (F684ZZ / MR74ZZ) | `-0.0040` | `-0.0097 .. +0.0017` | `-0.0120 .. +0.0040` | `-0.015 .. 0.01` | **PASS** | PASS (WC -0.012..+0.004 mm): precision js6 light transition fit on Ø4 mm gear shafts. |
| `S5A_WRIST_ZLAP_M2_BOLT_RADIAL_CLEARANCE` | Wrist Z-Lap Rack-to-Blade Joint | `+0.0750` | *WC governs (2D TP)* | `+0.0250 .. +0.1250` | `0.02 .. 0.15` | **PASS** | PASS (WC +0.025..+0.125 mm): anchored to CMM-09/CMM-10 ASME Y14.5 cylindrical TP Ø0.05 mm per part; guaranteed drop-in assembly without hand reaming. |
| `S5B_DOWEL_PIN_3MM_H7_M6_FIT` | Precision Alignment Dowels (Upper / Forearm / Split Palm) | `+0.0000` | `-0.0058 .. +0.0058` | `-0.0080 .. +0.0080` | `-0.012 .. 0.012` | **PASS** | PASS (WC -0.008..+0.008 mm): textbook H7/m6 locating transition fit for repeatable field reassembly. |
| `S5C_J6_MOTOR_SLEEVE_RADIAL_CLEARANCE` | J6 Motor Thermal Sleeve | `+0.3250` | `+0.2691 .. +0.3809` | `+0.2500 .. +0.4000` | `0.2 .. 0.45` | **PASS** | PASS (WC +0.25..+0.40 mm diametral / +0.125..+0.200 mm radial): guarantees slide-in motor serviceability with high-k thermal grease. |

---

## 2. Nonlinear Stack `S3` — `426-3MGT-15` Belt (`±0.50 mm`) + `C = 161.30 ±0.05 mm` Center Distance + `Ø18.0 mm` Backside Idler (`G6_CAD_ACTION_REQUIRED`)

| Corner Case | Center Distance (mm) | Belt Pitch (mm) | Open Pitch (mm) | Positive Slack (mm) | Solved Idler `z_i` (mm) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `nominal` | `161.300` | `426.000` | `425.166` | `+0.834` | `20.927` |
| `belt_short_cd_nominal` | `161.300` | `425.500` | `425.166` | `+0.334` | `23.585` |
| `belt_long_cd_nominal` | `161.300` | `426.500` | `425.166` | `+1.334` | `19.016` |
| `wc_tight_short_belt_long_cd` | `161.350` | `425.500` | `425.265` | `+0.235` | `24.328` |
| `wc_loose_long_belt_short_cd` | `161.250` | `426.500` | `425.066` | `+1.434` | `18.687` |

- **Belt-Only `±0.50 mm` Travel:** `4.569 mm` (`z_i = 19.016 .. 23.585 mm`).
- **Combined Belt `±0.50 mm` + Center-Distance `±0.05 mm` Worst-Case Travel:** **`5.641 mm`** (`z_i = 18.687 .. 24.328 mm`); remains short-mountable (`+0.235 mm` slack).
- **Frozen Rev2.11 Guard vs Exact `b_bot = -pi/2 - phi_bot` & `±0.20 mm` PC-ABS RFQ Tolerance (`G6_CAD_ACTION_REQUIRED`):** Frozen Rev2.11 CAD (`dome_study.py:210`) used `b_bot = -pi/2 + phi_bot` (`-1.131 mm` systematic belt undercount, placing `z_stad = 17.10..18.70 mm`). Under exact `b_bot = -pi/2 - phi_bot`, nominal `z_i` shifts to **`20.927 mm`** and WC tight `z_i` shifts to **`24.328 mm`** (`-5.328 mm` nominal / **`-5.528 mm` WC interference** into frozen `-Y` axle slot under `±0.20 mm` PC-ABS tol; `brk_cut_z = 19.00 mm` clashes `-10.528 mm` into the `5.00 mm` M5 top boss).
- **MANDATORY Pre-G6 Revision (`S3`):** (1) Fix `b_bot = -pi/2 - phi_bot` in `dome_study.py:210` & shift nominal `u_idler_z` to `20.93 mm`; (2) cut **`5.80 mm`** vertical `M5` slot travel (`z_i = 18.60 .. 24.40 mm`) on the hardened steel `j3_elbow_idler` bracket; (3) raise `j3_elbow_belt_guard` stadium to **`z_stad = 18.60 .. 24.80 mm`** (yielding **`+0.572 mm`** axle-slot & **`+0.872 mm`** wall WC clearance even with `±0.20 mm` PC-ABS tolerance) and raise `brk_cut_z >= 29.80 mm` (`+0.272 mm` WC top-boss clear); (4) trim `fore.f_shell_hi` & `fore.f_shell_lo` symmetrically `+3.5 mm` (`f_sh_x0: 50.5 → 54.0 mm`), clearing the raised elbow guard at `q3 = -115°` by `+0.7563 mm` 3D (`> 0.40 mm` dual PC-ABS tol) while covering `100%` of `f_cross_tie` (`X = 54.0..70.0 mm`) before printing/molding.

---

## 3. Summary of Mandatory Pre-G6 CAD Revisions (Before Cutting Stage-2 Metal)

1. **`S4B_1_J6_F684ZZ_WRIST_FLANGE_CLEARANCE`:** Add `2× Ø11.50 ±0.10 × 1.25 ±0.05 mm` relief counterbores on `wrist.wrist_flange` `+X` face at `Z = 0.0` (closed circular) & `Z = 13.6 mm` (intentional clean open-rim C-relief breaking `R = 19.00 mm` OD by `0.35–0.40 mm` to avoid a fragile CNC burr lip; `3.15 mm` solid web remaining) and extend the `3×` J6 gear shafts to `X = 63.00 mm` (`97.5%` bore engagement, `+0.35 mm` clear of counterbore floor) with `0.30 mm` inner-race thrust washers (zero `-X` E-clip inside the `0.25 mm` flange-to-floor gap).
2. **`S4B_2_J6_F684ZZ_GRIP_BODY_REAR_CLEARANCE`:** Switch the `3×` opposing `wrist.grip_body_rear` bearing seats to catalog shielded **`MR74ZZ`** (`Ø4×Ø7×2.50 mm`, `C_r = 255–310 N / C_0r = 107–115 N > 7.5×` stall FoS) in blind stepped `Ø6.985 ±0.010 × 2.50 +0.05/-0.00 mm` light Delrin/POM press-fit pockets (`-0.025..-0.005 mm` DuPont Delrin interference) with `Ø5.20 mm` clearance bore behind (`0.70 / 1.00 mm` integral solid `+X` POM shoulders; flush-bolted clearances `+0.30 mm` gears / `+1.00 mm` `j6_bevel_cap` / `+1.80 mm` `rack_l_track` web / `+2.20 mm` `14T` pinion) and extend `j6_transfer_gear` shaft to `X = 75.70 mm` (`0.60 mm` inside blind POM `rear_ear` wall).
3. **`S3_C211_426_3MGT15_BELT_AND_IDLER_TRAVEL`:** Fix `b_bot = -pi/2 - phi_bot` in `dome_study.py:210` & shift nominal `u_idler_z` to `20.93 mm`, cut `5.80 mm` vertical M5 slot travel (`z_i = 18.60..24.40 mm`) on the fixed-height `29.40 mm` hardened steel `j3_elbow_idler` bracket, raise `upper.j3_elbow_belt_guard` stadium to `z_stad = 18.60..24.80 mm` & `brk_cut_z >= 29.80 mm`, and trim `fore.f_shell_hi` & `fore.f_shell_lo` symmetrically `+3.5 mm` (`f_sh_x0: 50.5 → 54.0 mm`, `+0.7563 mm` 3D clear at `q3 = -115°`, `100%` `f_cross_tie` coverage).

---

## 4. Related Stage-2 Artifacts

- Single-hub release index: [`docs/concept_c_rev211_release_index.md`](concept_c_rev211_release_index.md)
- `55`-part First-Article Machining & RFQ Tolerance Pack: [`docs/concept_c_rev211_rfq_pack.md`](concept_c_rev211_rfq_pack.md) & [`docs/concept_c_rev211_rfq_pack.json`](concept_c_rev211_rfq_pack.json)
- `G6` detail-drawing & bench-protocol pack: [`docs/concept_c_rev26_g6_detail_pack.md`](concept_c_rev26_g6_detail_pack.md)
- Physical bench acceptance test cards (`G2–G15`): [`docs/concept_c_rev211_bench_test_cards.md`](concept_c_rev211_bench_test_cards.md)
