# TX-101 Rev 3.3f — Final Blind 4-Expert Pre-PO Audit (`PO-4`)

> **Date:** `2026-12-30` · **Audit Scope:** Stage-1 100% Off-the-Shelf Single-Axis Prototype Cart ([`stage1_bench_cart_verified.md`](stage1_bench_cart_verified.md) §4) & PR #5 Release Readiness
> **Verdict:** **`4 / 4 PASS` (`0` Open `P0` Defects) → `GO_STAGE1_BENCH_ONLY`**
> **Strict Gate Boundary:** `stage1_bench_ready = true`, `stage2_full_metal_ready = false`, `simulation_status = SIM_SCREENING_ONLY`, **`G2`–`G15` physical bench gates remain `OPEN`**. Zero SendCutSend metal and zero Stage-2 batch OEM RFQs (`Qty 100+`, [`g2_g3_vendor_rfq_pack.md`](g2_g3_vendor_rfq_pack.md)) are authorized by this Stage-1 verdict.

---

## 1. 4-Seat Blind Audit Scorecard (Round 1 → Round 2 Delta Verification)

| Seat | Independent Domain | Round 1 | Round 2 | Open `P0` | Key Findings Caught & Closed |
|---|---|---|---|---:|---|
| **Seat 1** | Mechanical CAD & Drivetrain | `FAIL` (`1 P0`) | **`PASS`** | `0` | Added missing **`72T` HTD-3M (`6 mm`) driven pulley** + separated `3.6:1` base belt (**`426-3M-6` preferred** / `423-3M-6` Gates GT3/HNBR/Kevlar @ `C = 140–141.8 mm`, or `C = 105.1 mm` for `354-3M-06`) from `2× 354-3M-06` upper coaxial belt; upgraded shaft **`Ø8 × 150 mm`** D-cut, straddle-mount `20T`, steel `12→8 mm` coupler, extended-hub set-screw; warned *do not cut existing bench DXFs* for `BDPG-60-110`. |
| **Seat 2** | Controls & Sim Parity | **`PASS`** (`0 P0`) | **`PASS`** | `0` | Verified **`mjEQ_WELD = 0`** across Wegiel30 `8/8` + `22/22` & HF `87/106 (82.1%)`, Panel #172 separation, and `tx101_rev33f@1.1.0` parity. Recommended **`AMT212D-V` (`14-bit`, `$75.14`)** over `AMT212A-V` (`+$8.47`, `4×` resolution, native `14-bit` framing); added pre-energize **`n_plan = 15.0 / n_total = 54.0:1`** note (`slip_residuals_rad()`), and separated `SO-101 Sim Twin v2.1 Gate 3b (0/15)` vs real bench `(7/15 partial)`. |
| **Seat 3** | Electrical, Thermal & BOM | `FAIL` (`2 P0`) | **`PASS`** | `0` | Replaced ineffective **`10 A` slow-blow dump fuse** (won't open at `7.27 A / 174.5 W` stuck-ON fault!) with **`90–125 °C` thermal cutout bonded to `HS25` chassis** + PSU foldback; added **`10–12 V` gate-drive rail/level-shifter**, **`5.0 V` aux reg + `LM4040B25` bias R**, `10–100 kΩ` G–S pull-down, and `10–22 Ω` `R_g` for `PSMN4R8-100BSE`; added **`THVD1450DR VCC = 3.3 V` (NEVER `5 V`!)**, `G4` E-stop/fast-decay clamp row, and `SWB-03` economizer rule; verified exact **`$526.81–$536.33`** core subtotal. |
| **Seat 4** | IP, FTO, Honesty & Release | `FAIL` (`1 P0`) | **`PASS`** | `0` | Cleared **`G0-IP #6`** public hygiene (`0` internal identifiers/paths/emails across `README.md`, `BOM.md`, `docs/`, screener); verified `G11-FTO` default vs `LPS28DFW` quarantine & `Arasan v27.0` (`MIT`) vs archived `Stockfish 19` (`GPL-3.0`); unified **`SWB-03`** to **`$32.67` official StepperOnline** (reseller `~$61.62`); reconciled **`BOM.md` §5** (`$819–$1,371+` + `+$825–$990+` = **`$1,644–$2,361+`**); softened RFQ ferrite wording to preference. |

---

## 2. Verified Stage-1 Checkout Summary (`~$527–$536` Core / `~$616–$684` w/ Est. Kits)

- **Recommended core retail rows (excl. ship/tax):** **`$526.81–$536.33`** (`BDPG-60-110-24V-3000-R15` `$210.00` + `SWB-03` `$32.67` + `2× 354-3M-06` `$2.66` + `AMT212D-V` `$75.14` + `AMT-06C-1-036` `$33.64–$36.63` + `2× THVD1450DR` `$4.62` + `DRV8873H-Q1EVM` `$106.73–$113.26` + `LAUNCHXL-F280049C` `$61.35`).
- **Estimated bench hardware & `G15` kit extras:** `+$89–$148` (`72T`/`20T`/coupler/`Ø8×150 mm` shaft kit `$45–$75` + `426-3M-6` belt `$6–$12` + `SOIC-8→DIP`/passives `$3–$6` + `G15` chopper/gate-drive/thermal-cutout kit `$35–$55`).
- **Total before optional `G4` E-stop/relay, `24 V ≥ 10 A` PSU, shipping & tax:** **`~$616–$684`** *(zero OEM RFQs)*.

---

## 3. Mandatory Pre-Energize & Stage-1 Bench Checks (Non-Blocking Carry-Forwards)

1. Download official **Anaheim `BDPG-60-110` STEP/3D PDF** before printing the final `A1` motor adapter plate (do **not** cut existing bench DXFs).
2. Confirm live checkout stock/price immediately before placing orders (`DRV8873HPWPRQ1` / `EVM`, `SWB-03` official store `$32.67`, `LAUNCHXL-F280049C` TI Store / Mouser).
3. Firmware pre-energize: parameterize **`n_plan = 15.0` (`n_total = 54.0:1`)** so `slip_residuals_rad()` does not false-trip vs `50.4:1`; clamp `DRV8873H` `ITRIP` / `≤ 3.0 A` (`I_stall` unpublished).
4. Electrical safety before power-on: tie **`THVD1450DR` `VCC = 3.3 V` (NEVER `5 V`!)**, `AMT212D-V` `VDD = 5.0 V`; verify **`90–125 °C` thermal cutout** bonded to `HS25` chassis; verify `10–12 V` gate drive for `PSMN4R8-100BSE` + `G15` Shot 1–4 scope proof + `G4` E-stop fast-decay Zener/TVS clamp before `> 1.4 rad/s`.
5. `SWB-03` bench test: measure coil `R`/`L` + oscilloscope `t_eng`, test `12 V` PWM hold economizer (`11.5 W → ~2.88 W`) with recirculating diode switched out on `K1` open, and run `209.4 N` static belt-ratchet test during `A2`.
6. Non-blocking repo `P2` polish: sync `388.94 mm` note in Stage-2 `g2_g3_vendor_rfq_pack.md:30` & legacy docstrings in `cad/tx101_g3_bench_rig.py`, add SPDX headers to 6 legacy RC2 files in `simulation/*.py`, align `README.md` `227` vs `221` solid-count note, update `tx101_g3_turret_mass_sweep.py` `-X` motor offset after STEP lands, and verify `HS25` adiabatic pulse curve + `PSMN4R8-100BSE` `55 °C` FBSOA curve during `G15`.
