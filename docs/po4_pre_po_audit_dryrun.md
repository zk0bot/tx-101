# TX-101 Rev 3.3f — `PO-4` Blind 4-Expert Pre-PO Audit Dry-Run (Sprint 8)

> **Status:** `HOLD_PRE_PO` — **`PO-4` remains `pending`** until `PO-1` vendor quotes (`G3` ferrite PMDC motor + `G2` non-PM brake) close and a final blind re-audit passes with **0 open P0s**.
> **Initial Blind Audit Verdict:** **`FIX_P0_FIRST`** (`4` P0, `8` P1, `2` P2 findings across S1 Mechanical/CAD, S2 Controls/Sim, S3 Electrical/BOM, S4 `G0-IP`/Supply).
> **Post-Remediation Status:** **ALL `14/14` findings (`F-01`–`F-14`) remediated & re-verified** (see exact evidence below). Physical bench gates **`G2`–`G15`** remain **`OPEN`** (`SIM_SCREENING_ONLY`).

---

## 1. Findings & Remediation Log (`F-01`–`F-14`)

| ID | Sev | Seat | Blind Audit Finding | Remediation Applied | Verification |
|---|---|---|---|---|---|
| **`F-01`** | **P0** | S4 `G0-IP` / BOM | `BOM.md` listed `LPS28DFW` (`10×`) as `BENCH-FIRST · BUY` with no FTO warning and omitted `G11-FTO` | Demoted `LPS28DFW` to `EXPERIMENTAL_RESEARCH_ONLY_PENDING_FTO_COUNSEL` (`qty=0`, lab-only); added `G11-FTO` default (`SGT-1/350-TY11`/`BF350-3AA`, `INA333AIDGKR`/`HX711`, unpotted silicone pad) | `BOM.md` §§1, 3 |
| **`F-02`** | **P0** | S3 Electrical / S4 IP | `DRV8873HPWPR` used instead of `DRV8873HPWPRQ1` (`HPWPT` NRND); `ip_legal_and_fto_screening.md` recommended banned `DRV8874` | Standardized **`DRV8873HPWPRQ1`** across `BOM.md`, `g8_carrier_pcb_notes.md`, `g15_chopper_electrical_notes.md`, and `ip_legal_and_fto_screening.md`; added `DRV8873HPWPT` to `DO-NOT-BUY`; removed `DRV8874` recommendation (`DRV8243H-Q1` #3 backup only) | All 4 docs updated |
| **`F-03`** | **P0** | S3 BOM / S1 Mech | `BOM.md` marked legacy `HTD-3M-324` (`116 mm`, 30 mm short!) as `BENCH-FIRST` | Replaced with Rev 3.3f **`354-3M-6` (`118T`)** (`140.0 mm` centers, `352.0 mm` loop, `2.0 mm` take-up) | `BOM.md` §3 |
| **`F-04`** | **P0** | S1 CAD / DFM | `tx101_rc2_g6_proto.py` had `-2.375 mm` turret side-plate asymmetry + misaligned bore Zs (fixing exposed `0.30 mm` `upper`/`forearm` & `2.54 mm` `forearm`/`j4_clevis` web overlaps at `q=0`) | Centered turret plates symmetrically at **`Y = ±34.00 mm`**, unified **`bore_z = 93.75 mm`**, bumped `upper_flange_mm = 34.0` & `j4_clevis_flange_mm = 34.0` (**`+0.82 mm`** bottom-web Z clearance on both telescoping joints!), refreshed stale comments | `gemcad_check_step`: **`interference_free: true`, `colliding_pair_count: 0`, `8/8` valid solids**; `upper` & `j4_clevis` `sheet_metal` DFM **`PASS` (`findings: []`, `spread=0.0`)**; `tx101_sheet_nesting.py` **`9/9` DXFs (`zero_overlap_verified: true`)** |
| **`F-05`** | **P1** | S2 Sim Physics | `tx101_challenging_tasks.py` ignored `grip_forcerange`; `±10.71 N` coupled 1:1 halved pinch to `5.36 N/jaw`; pad gap `[2.60, 86.60] mm` vs SSOT `[0.60, 84.60] mm` | Wired `grip_forcerange=21.43` (`10.715 N/jaw`) into `a_j6`; centered `pad_l`/`pad_r` `pos_y=0.0` (exact **`[0.60, 84.60] mm`** gap) | Re-ran suite: **`8/8 PASS` zero-weld** |
| **`F-06`** | **P1** | S2 Controls / Sim | `task_5` hardcoded `belt_slip_deg=0.0` and read own `qfrc_applied[0]`; `task_4` used raw dof indices `[1],[2],:4` | Replaced `task_5` check with independent actuator-force residual (`d.actuator_force[0]`) + lag observer & added `"belt_slip_model": "rigid_joint_not_modeled"`; switched `task_4` to exact `jnt_dofadr` lookup | Re-ran suite: `obs_tau=8.96 N·m`, `lag=0.127 rad`, `recover_err=0.00°`, **`8/8 PASS`** |
| **`F-07`** | **P1** | S3 Electrical | `stage1_bench_cart_verified.md` listed `IRLZ44N` (`55 V`), violating `g15` `V_DS >= 60 V`, & omitted dump-path fuse | Removed `IRLZ44N` (moved to `BOM.md` `DO-NOT-BUY`); standardized **`PSMN4R8-100BSE` (`100 V`)** + **`10 A` slow-blow dump-path fuse / thermal cutout** (`174.5 W` stuck-ON protection) | `stage1_bench_cart_verified.md`, `BOM.md`, `g15_chopper_electrical_notes.md` |
| **`F-08`** | **P1** | S3 BOM | `BOM.md` left verified `G4`/`G8`/`G10`/`G15` SKUs `NOT YET FROZEN` & cited oversized Warner `FSB/XS` | Synced `Pilz PNOZ s4`/`PSR-MC20`/`G7SA`/`XW1E`, `THVD1450DR`, `AMT212B-V`/`AMT213B-V`/`AMT-06C-1-036`, `HS25 3R3 J`/`63MXG4700MEFCSN25X35`/`LM4040B25`/`TLV3201`/`0.1%` dividers, and **`Miki Pulley BXW-02/03`, `Ogura MCNB-2/5`, `KEB Combistop 08`** | `BOM.md` §3 |
| **`F-09`** | **P1** | S3 RFQ / Mech | `g2_g3_vendor_rfq_pack.md` conflated `3.0:1/3.6:1` base reduction belt (`388.94 mm`) with `1:1` `24T/24T` upper coaxial coupler (`354-3M-6`) | Clarified exact separation in `G3` RFQ item #4 | `docs/g2_g3_vendor_rfq_pack.md` |
| **`F-10`** | **P1** | S1 Mass / S2 Torque | `tx101_mass_rollup.py` carried pre-truss masses; docs omitted `4.72 N·m` continuous thermal margin | Updated `CAD_PARTS_CATALOG` to exact post-`F-04` OCCT masses & CoMs (`turret 126.0`, `upper 113.4 / 0.070`, `forearm 92.3 / 0.0775`, `j4_clevis 34.8`, `bridge 8.1`); added `4.518 N·m = 95.7%` continuous margin caution | `test_tx101_mass_rollup.py` (`4/4` PASS), `so101_dropin_sim_report.md`, `challenging_tasks_benchmark.md` |
| **`F-11`** | **P1** | S1 CAD | `tx101_slim_chess_fingertips.py` docstring said `5.80` vs `5.0 mm`; `tx101_g11_fto_strain_finger.py` had `carrier_x_center_mm: 98.0` (1 mm overhang) | Fixed docstring (`5.0 mm` nominal / `≤ 5.8 mm` w/ tape) & centered `carrier_x_center_mm: 97.0` flush inside `124.0 mm` beam | Both CAD scripts clean |
| **`F-12`** | **P1** | S4 `G0-IP` | `ip_legal_and_fto_screening.md` cited `5052-H32` instead of `6061-T6` for `G11-FTO` flexure beam | Corrected to **`6061-T6`** (`FoS = 9.10×`) | `docs/ip_legal_and_fto_screening.md` |
| **`F-13`** | **P2** | S3 Docs | Stale contradictions: `7/7` vs `8/8`, `479.8/3.76/4.52×` vs `479.2/3.70/4.60×`, `221` vs `205` solids, `ring_insert` `6`-spec subset vs `20` | Reconciled explicitly across `README.md`, `so101_dropin_sim_report.md`, `challenging_tasks_benchmark.md`, `rev3_simplification_and_audit.md`, `tx101_challenging_tasks.py` | Clean doc parity |
| **`F-14`** | **P2** | S1/S2/S3 Comments | Stale comments: `tx101_rev33_dropin.xml:84` (`4-bar`), `g15_chopper_electrical_notes.md:89` (`V_pull` on `V_off` only), `g6_proto.py` comments, `model_*.xml` `a_j6` `±6 N·m` note | Fixed XML comment (`virtual-hinge + symmetric dual-slide`), clarified `V_pull` (`V_off` only), updated `g6_proto.py` comments, noted `model_*.xml` `a_j6` `±6 N·m` RC2 parity in `so101_dropin_sim_report.md` | Clean comments |

---

## 2. Verified-Clean Spot Checks (Independent Audit)
- `28.2500 V` brake-chopper divider (`LM4040B25`: `[28.142, 28.358] V`, `V_off`: `[27.631, 27.869] V`).
- `354-3M-6` upper belt math (`352.0 mm` loop + `2.0 mm` jackscrew take-up).
- `G11-FTO` `6061-T6` flexure (`FoS = 9.10×`).
- `cad/tx101_slim_chess_fingertips.py` M3 fit & `fdm` DFM (`0.0%` overhang, `findings: []`).
- `simulation/tx101_rev33_dropin.xml` kinematics (`0.04 mm`).
- `simulation/tx101_retargeting_eval.py` Option 1 exact reproduction (`1,200/1,200` chess; `1,175/1,175` SO-101→Rev 3.3f).

## 3. Next Gate To Clear `PO-4`
1. Close **`PO-1`** by capturing vendor quotes/datasheets for `G3` Branch A ferrite PMDC motor and `G2` non-PM spring-applied `24 V` brake ([`g2_g3_vendor_rfq_pack.md`](g2_g3_vendor_rfq_pack.md)).
2. Re-run **final blind 4-expert Pre-PO freeze audit** against frozen vendor SKUs; confirm **0 open P0s** before flipping `overall_verdict` to `"GO"`.
