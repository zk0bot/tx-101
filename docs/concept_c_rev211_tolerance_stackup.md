# TX-101 Stage-2 `Concept C-Rev2.11` — First-Article Subassembly Tolerance Stack-Up & Fit-Sensitivity Audit

> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **Stage-1 Bench Order:** `GO_STAGE1_BENCH_ONLY` *(Founder `HOLD`, zero spend)* · **Zero Fabricated Quotes**
> **Deterministic Verification:** `11/11` linear radial/axial stack-ups **PASS** (both Worst-Case & 3-sigma RSS) + nonlinear `426-3MGT-15` belt/CD/idler sensitivity **PASS** · `8/8` automated invariants PASS.
> **Primary Anchors:** [`cad/tx101_concept_c_rev2_dome_study.py`](../cad/tx101_concept_c_rev2_dome_study.py), [`docs/concept_c_rev211_rfq_pack.json`](concept_c_rev211_rfq_pack.json), [`docs/concept_c_rev211_hardware_kit.json`](concept_c_rev211_hardware_kit.json), ISO 286-2 (`H7`/`js6`), ISO 492 (Normal bearing class), ISO 13050 (`±0.50 mm` belt length).

---

## 1. Linear Radial & Axial Stack-Up Summary (`11/11` WC & RSS PASS)

| Stack ID | Subsystem | Mean (mm) | RSS Range (mm) | Worst-Case Range (mm) | Required Bound (mm) | Verdict | Key G6 Finding |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `S1A_J1_6810_OUTER_RADIAL_FIT` | J1 Base Spindle (6810-2RS) | `+0.0215` | `+0.0052 .. +0.0378` | `+0.0000 .. +0.0430` | `0.0 .. 0.05` | **PASS** | PASS (WC 0.000..+0.043 mm): textbook stationary-outer-ring H7 slip fit; zero bore distortion. |
| `S1B_J1_6810_INNER_RADIAL_FIT` | J1 Base Spindle (6810-2RS) | `-0.0060` | `-0.0160 .. +0.0040` | `-0.0200 .. +0.0080` | `-0.025 .. 0.015` | **PASS** | PASS (WC -0.020..+0.008 mm): textbook rotating-inner-ring js6 light transition fit. |
| `S1C_J1_SPINDLE_BASEPLATE_AXIAL_GAP` | J1 Base Spindle (6810-2RS) | `+2.0000` | `+1.8882 .. +2.1118` | `+1.8500 .. +2.1500` | `1.0 .. 3.0` | **PASS** | PASS (WC +1.85..+2.15 mm): ample clearance; brg_housing 17.00 mm inner shoulder + 2x 7.0 mm seats fit cleanly inside 37.0 mm housing. |
| `S2A_J3_6804_OUTER_RADIAL_FIT` | J3 Elbow Coaxial (6804-2RS) | `+0.0180` | `+0.0043 .. +0.0317` | `+0.0000 .. +0.0360` | `0.0 .. 0.045` | **PASS** | PASS (WC 0.000..+0.036 mm): zero outer-ring crush in 7.20 mm 6061 boss. |
| `S2B_J3_6804_INNER_RADIAL_FIT` | J3 Elbow Coaxial (6804-2RS) | `-0.0050` | `-0.0132 .. +0.0032` | `-0.0165 .. +0.0065` | `-0.02 .. 0.012` | **PASS** | PASS (WC -0.0165..+0.0065 mm): textbook js6 light transition fit on hollow coaxial sleeve. |
| `S2C_J3_6804_TO_24T_PULLEY_AXIAL_GAP` | J3 Elbow Coaxial (6804-2RS) | `+0.3350` | `+0.2364 .. +0.4336` | `+0.2000 .. +0.4700` | `0.1 .. 0.6` | **PASS** | PASS (WC +0.20..+0.47 mm): zero pulley-to-outer-ring rub; optional 0.20 mm inner-race shim washer at G6. |
| `S4A_J6_F684ZZ_RADIAL_POCKET_FIT` | J6 Gearbox & Split Palm (F684ZZ) | `+0.0115` | `+0.0030 .. +0.0200` | `+0.0000 .. +0.0230` | `0.0 .. 0.03` | **PASS** | PASS (WC 0.000..+0.023 mm): slip-in flanged bearing fit with DIN 6799 E-clip axial retention. |
| `S4B_J6_F684ZZ_REAR_WALL_CLEARANCE` | J6 Gearbox & Split Palm (F684ZZ) | `+0.6600` | `+0.5819 .. +0.7381` | `+0.5500 .. +0.7700` | `0.4 .. 0.9` | **PASS** | PASS (WC +0.55..+0.77 mm): proves 4.00 mm F684ZZ with 1.00 mm outer flange NEVER protrudes into X=68.0..72.5 gear cavity (+1.05..+1.27 mm to gears). |
| `S4C_J6_RACK_AXIAL_GUIDANCE_CLEARANCE` | J6 Gearbox & Split Palm (F684ZZ) | `+0.2500` | `+0.2076 .. +0.2924` | `+0.1900 .. +0.3100` | `0.15 .. 0.35` | **PASS** | PASS (WC +0.19..+0.31 mm): guaranteed zero rack bind (>0.15 mm) and tight axial guidance (<0.35 mm). |
| `S4D_J6_ISO13857_SLOT_PINION_DEPTH` | J6 Gearbox & Split Palm (F684ZZ) | `+14.5000` | `+14.4293 .. +14.5707` | `+14.4000 .. +14.6000` | `14.0 .. 15.0` | **PASS** | PASS (WC 14.40..14.60 mm): 7.2x ISO 13857 Table 4 minimum even at worst-case minus corner. |
| `S5A_WRIST_ZLAP_M2_BOLT_RADIAL_CLEARANCE` | Wrist Z-Lap Rack-to-Blade Joint | `+0.0750` | `+0.0396 .. +0.1104` | `+0.0250 .. +0.1250` | `0.02 .. 0.15` | **PASS** | PASS (WC +0.025..+0.125 mm): guaranteed drop-in assembly without hand reaming. |

---

## 2. Nonlinear Stack 3 — `426-3MGT-15` Belt (`±0.50 mm`) + `C = 161.30 ±0.05 mm` Center Distance + `Ø18.0 mm` Backside Idler

| Corner Case | Center Distance (mm) | Belt Pitch (mm) | Open Pitch (mm) | Positive Slack (mm) | Solved Idler `z_i` (mm) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `nominal` | `161.300` | `426.000` | `425.166` | `+0.834` | `17.067` |
| `belt_short_cd_nominal` | `161.300` | `425.500` | `425.166` | `+0.334` | `18.578` |
| `belt_long_cd_nominal` | `161.300` | `426.500` | `425.166` | `+1.334` | `15.739` |
| `wc_tight_short_belt_long_cd` | `161.350` | `425.500` | `425.265` | `+0.235` | `18.904` |
| `wc_loose_long_belt_short_cd` | `161.250` | `426.500` | `425.066` | `+1.434` | `15.497` |

- **Belt-Only `±0.50 mm` Travel:** `2.839 mm` (`z_i = 15.739 .. 18.578 mm`).
- **Combined Belt `±0.50 mm` + Center-Distance `±0.05 mm` Worst-Case Travel:** **`3.407 mm`** (`z_i = 15.497 .. 18.904 mm`).
- **Guard & Slot Clearance at Combined Worst-Case (`z_i = 18.904 mm`):** **`PASS`** (clears `R_in = 9.6 mm` inner blister wall at `19.30 mm` by **`+0.396 mm`** and `-Y` `r = 2.8 mm` axle slot at `19.00 mm` by **`+0.096 mm`**; positive take-up slack `+0.235 mm > 0`).
- **Actionable `G6` Drawing Callout:** Specify **`3.60 mm`** vertical `M5` slot travel (`z_i = 15.40 .. 19.00 mm`) on the hardened steel `j3_elbow_idler` bracket to absorb the combined worst-case belt + center-distance stack-up (`3.407 mm`), and optionally extend `j3_elbow_belt_guard` stadium elongation `+1.6 → +2.0 mm` (`z_stad_hi = 19.10 mm`) at `G6` tooling release to retain full `+0.60 mm` nominal wall clearance.

---

## 3. Related Stage-2 Artifacts

- Single-hub release index: [`docs/concept_c_rev211_release_index.md`](concept_c_rev211_release_index.md)
- `55`-part First-Article Machining & RFQ Tolerance Pack: [`docs/concept_c_rev211_rfq_pack.md`](concept_c_rev211_rfq_pack.md) & [`docs/concept_c_rev211_rfq_pack.json`](concept_c_rev211_rfq_pack.json)
- `G6` detail-drawing & bench-protocol pack: [`docs/concept_c_rev26_g6_detail_pack.md`](concept_c_rev26_g6_detail_pack.md)
- Physical bench acceptance test cards (`G2–G15`): [`docs/concept_c_rev211_bench_test_cards.md`](concept_c_rev211_bench_test_cards.md)
