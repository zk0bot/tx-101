# TX-101 — 60-Second Guest Contributor Quickstart & Hub

> **Status:** `PRE_G3_PROTOTYPE_BRANCH` — Everything below runs locally on **permissive open-source tooling only** (`Apache-2.0` / `MIT` / `BSD`), with **zero binary CAD blobs committed to git**, **zero external CDN requests**, and **zero physical hardware required**. Physical validation gates **`G2`–`G15`** remain **`OPEN`**.

---

## 1. Run the One-Command Guest Verifier & Full Suite (`< 3 s`)

```sh
python3 -m venv .venv && . .venv/bin/activate
pip install pytest "mujoco==4.2.0"
python software/verify_tx101_branch.py --with-pytest
```

Expected: **`7/7 PASS` (`~2.5 s`)** — audits `6/6` zero-CDN offline HTML tools, `100%` relative Markdown links, `65/65` Apache-2.0 SPDX headers, `0` binary CAD/PDF blobs, `0` prohibited trademark/path hits, `10/10` commissioning self-test checks (`~4.6 ms`), and **`137 passed`** `pytest` (incl. `13/13` Rev 2 soup-to-nuts free-base MuJoCo 4.2.0 bench-deployment, harness, camera & **4 adversarial design-audit CI guard tests** for bilateral wrist symmetry, `480 mm` reach keepouts, C-clamp cable crush clearance, and CAD↔MuJoCo camera SSOT parity in `test_tx101_bench_deployment_e2e.py`; plus end-to-end `MuJoCo 4.2.0 → EQG → EpisodeBenchMeta` integration `test_tx101_e2e_episode.py`, non-blocking off-box telemetry spool & ring-buffer watchdog `tx101_telemetry_spool.py`, `G13` COTS lead-screw gripper (`J6-LS`: `Tr8×8`/`Tr8×2`/`M5`) vs. planetary revolute trade study `tx101_gripper_trade_study.py`, `G7` LeRobot v3 adapter + `retract_safely()` + LeRobotDataset v3.0 quarantine validator, born-compliant `EpisodeBenchMeta` validator with explicit SI `units` manifest, `export_outcome_blind_bundle()` SHA-256 blind pre-registration, camera beat-age percentiles (`p50`/`p95`/`max` + duplicate count), & `target_error_applicable` gating, `LowLightBrakeParkStateMachine` `0 W` dark park, segment-boundary `action_is_pad` leak guard, hardened MuJoCo `4.2.0` mechanical eval predicates `tx101_eval_predicates.py`, & GR00T `modality.json` draft, `E2` current clamping, `S3` coaxial belt-slip detection, `G15` regen-bus, `E96` comparator tolerance & hot-swap ODEs, `G8` thermal derating + `3.0 s` stall-timeout + 6-channel carrier PCB copper-area/thermal-via audit, `G9` ISO/TS 15066 MuJoCo `4.2.0` `m_eff(q)` screening, `G11-FTO` strain-gauge bridge & `LDT0-028K` `ISR_N` signal-chain model, `G12` default-on self-collision keep-out guard + `plan_safe_retract()` escape planner + `S4` FFT acoustic pluck & OLS stiffness-drift diagnostics + `10`-check commissioning self-test CLI, `G10` `AMT21` homing/brownout recovery, `RS-485` `115.2 k–2 Mbaud` polling/parity audit & `G6`/`G10` zero-CNC tolerance stack-up audit, `G13` wrist/gripper `J4–J6` torque/thermal screening + total arm mass/static-torque rollup, `G14` backlash deadband audit & full-dress `G11-FTO` MuJoCo `4.2.0` pick-place comparison, `B6` station battery runtime & brake-economizer power budget, integrated `80`-event multi-fault soak, and 72-hour endurance Monte Carlo).

Run the standalone pure-stdlib first-power-on commissioning self-test (`< 5 ms`, exit `0` + JSON report):

```sh
python software/tx101_commissioning_selftest.py
```

---

## 2. Regenerate Any Zero-CNC CAD Package (`.STEP`, `.STL`, `.DXF`, JSON)

```sh
pip install "build123d==0.12.0" "ezdxf==1.4.4" "trimesh==5.1.1" "manifold3d==3.5.4"
python cad/tx101_rc2_g6_proto.py --out /tmp/tx101_g6_out
python cad/tx101_b6_battery_dock.py --out /tmp/tx101_b6_out
python cad/tx101_epdm_bumpers.py --out /tmp/tx101_epdm_out
python cad/tx101_g3_bench_rig.py --out /tmp/tx101_g3_rig_out
python cad/tx101_g11_fto_strain_finger.py --out /tmp/tx101_fto_finger_out
python cad/tx101_belt_tensioner_audit.py --out /tmp/tx101_tensioner_out
python cad/tx101_witness_pin_jig.py --out /tmp/tx101_witness_out
python cad/tx101_belt_access_cover.py --out /tmp/tx101_belt_cover_out
python cad/tx101_base_deflector_skirt.py --out /tmp/tx101_skirt_out
python cad/tx101_cnc_bearing_hubs.py --out /tmp/tx101_cnc_hubs_out
python cad/tx101_sheet_nesting.py --out /tmp/tx101_nest_out
```

All scripts share **`0.187"` (`6061-T6`)** and **`0.100"` (`5052-H32` / flat `6061-T6`)** SendCutSend-compatible stock thicknesses and require zero CNC billet milling. `tx101_sheet_nesting.py` cross-checks all **`9` unique flat DXFs (`12` instances)** against OpenCASCADE 3D volume (`+0.01% to +0.11%`) and packs the `0.187"` set onto a single **`12×24 in`** blank (`51.41%` sheet / `72.81%` min-blank net utilization) and the `0.100"` `5052-H32` set onto a single **`12×12 in`** blank (`6.77%` / `55.35%`). See [`../cad/README.md`](../cad/README.md) for full metrology tables, DFM audits, nesting SVGs, and `DIN 985` through-bolt guidance.

| Script | Purpose | Gate / Status |
|---|---|---|
| [`../cad/tx101_rc2_g6_proto.py`](../cad/tx101_rc2_g6_proto.py) | Core `6061-T6`/`5052-H32` arm frame, `J4` `+120°` clevis, `12°` front-cam bracket, `4.3 g` PETG wrist-cam cradle, `G11` waffle mold | `PRE_G3_PARAMETRIC_DRAFT` |
| [`../cad/tx101_b6_battery_dock.py`](../cad/tx101_b6_battery_dock.py) | Optional generic blank `XT60` `18–20 V` UPS dock (`0` OEM latch/contour geometry) | `PRE_G15_MODULAR_DRAFT` |
| [`../cad/tx101_epdm_bumpers.py`](../cad/tx101_epdm_bumpers.py) | `5` clip-on hollow-bulb EPDM guard profiles (`17/17` valid assembly, `0.0 mm³` overlap, `A_eff ≥ 1.20 cm²`) | `PRE_G9_CAD_SCREENING` |
| [`../cad/tx101_g3_bench_rig.py`](../cad/tx101_g3_bench_rig.py) | Single-axis `G3`+`G15` bench stand (`116 mm` `HTD-3M-324` centers, `HS25` heatsink, coaxial `AMT21` bracket) | `PRE_G3_BENCH_FIXTURE_DRAFT` |
| [`../cad/tx101_g11_fto_strain_finger.py`](../cad/tx101_g11_fto_strain_finger.py) | Patent-clean `G11-FTO` foil strain-gauge flexure finger + passive unpotted waffle pad (`26.58 g`/finger) | `PRE_G11_FTO_CAD_SCREENING` |
| [`../cad/tx101_cable_slim_fingertips.py`](../cad/tx101_cable_slim_fingertips.py) | Optional bolt-on `1.2 × 6.4 mm` `304 SS` cable-clip slim blades (`3.0 mm` press width `< 8.0 mm` slot; `1/23` `spec06` zero-weld proof) | `SIM_SCREENING_ONLY / EXPERIMENTAL` |
| [`../cad/tx101_belt_tensioner_audit.py`](../cad/tx101_belt_tensioner_audit.py) | Rigid locked-jackscrew `HTD-3M-324` tensioner (`36T/24T @ 116 mm = 322.283 mm`, `11.62–11.63T` mesh, `52.16 g`, `0.0 mm³` overlap) | `PRE_G3_CAD_SCREENING` |
| [`../cad/tx101_witness_pin_jig.py`](../cad/tx101_witness_pin_jig.py) | Printable `3.2 mm` M3 witness-pin & `±5.0°` brake-sag gauge kit (`35.93 g` PETG, `3/3` `fdm` DFM `findings=[]`, `0.0 mm²` overhang) | `PRE_G10_CAD_SCREENING` |
| [`../cad/tx101_belt_access_cover.py`](../cad/tx101_belt_access_cover.py) | `F2`/`G12` split side-access belt cover (`71.40 × 21.16 mm` `5052-H32`) + `1.60 mm` TPU gasket (`+11.43 g`, `+0.50 mm` witness clear, `DXF +0.0134%`, `M3 × 12 mm` stack) | `PRE_G6_CAD_SCREENING` |
| [`../cad/tx101_base_deflector_skirt.py`](../cad/tx101_base_deflector_skirt.py) | Smooth `35.06°` FDM anti-trap base skirt (`r=65.25 → 96.0 mm`, `0.0 mm²` overhang, `45°` gable `HS25`/cable slot, `0.0 g` moving mass) + `wrist_cam_cradle_fdm` FOV audit (`+21.85°` margin, `J4 +120°` clear) | `PRE_G6_CAD_SCREENING` |
| [`../cad/tx101_cnc_bearing_hubs.py`](../cad/tx101_cnc_bearing_hubs.py) | Optional drop-in `2.5D` CNC `6061-T6` endurance hubs (`v1-Pro-Hubs` over zero-CNC default): `J1` `Ø52 H7` + `Ø44` hollow bore (`103.36 g`) & `J2/J3` `Ø16 H7` + `R=23.0` witness ear (`25.38 g`), `4/4` valid / `0.0 mm³` overlap | `PRE_G6_CAD_SCREENING` |
| [`../cad/tx101_sheet_nesting.py`](../cad/tx101_sheet_nesting.py) | Zero-overlap MaxRects laser-cut nesting & DXF-vs-OCCT parity check (`9/9` DXFs, `12` inst, `+0.01%–+0.11%`, `12×24 in` `51.41%`/`72.81%`) | `PRE_G6_NESTING_SCREENING` |
| [`../cad/tx101_pivot_dust_boots.py`](../cad/tx101_pivot_dust_boots.py) | `TPU 95A` split wrap-on pivot dust boots for `J2`/`J3`/`J4` `F688-2RS` bearings (`0.0 mm²` overhang) | `PRE_G6_CAD_SCREENING` |
| [`../cad/tx101_bench_deployment_kit.py`](../cad/tx101_bench_deployment_kit.py) | Rev 2 audited bench kit (`66` solids): `760×700×38 mm` desk, universal `4-in-1` sub-plate, `2×` steel C-clamps (`≥29 mm` cable gap), `G4` E-stop (`R=576 mm`), IP2X `24 V/15 A` PSU, `B6` dock, Mini-PC (`R=534 mm`), gusseted `3030` `top_cam` boom & `11` cables | `PRE_G6_CAD_SCREENING` |

---

## 3. Open Zero-CDN Offline Browser Tools

Double-click any HTML file directly in a local browser — **zero build step, zero server, zero internet required**:

| Tool | Purpose |
|---|---|
| [`../tools/belt-tuner/index.html`](../tools/belt-tuner/index.html) | WebAudio FFT acoustic pluck tuner for `HTD-3M-324` tensioning + `0/24/48 h` CSV run-in log |
| [`../tools/reach-inspector/index.html`](../tools/reach-inspector/index.html) | Click/drag 3-DOF reachability (`RC2 +95°` vs. `G6 +120°` + live `G12` keep-out), `E2` `3 A` parallelogram & `DRV8873` `Tj` calculator |
| [`../tools/tactile-cal/index.html`](../tools/tactile-cal/index.html) | `G11`/`G11-FTO` dead-weight curve-fitter (`strain`, `FSR`, `EXP` barometer w/ patent banner), `k`/`μ` estimator & `SoftCloseStateMachine` JSON/CSV export |
| [`../tools/chopper-calc/index.html`](../tools/chopper-calc/index.html) | `G15` active brake-chopper & `E96` tolerance calculator (`SMCJ26A` knee margin, `0–80 ms` `dt=10 µs` ODE canvas, hot-swap droop & JSON copy) |
| [`../tools/brake-power-calc/index.html`](../tools/brake-power-calc/index.html) | `G4`/`B3` spring-brake `RL` fast-decay flyback (`0.7 V` vs `24.7/33.7/36.7 V` TVS+D) & `B6` `129.6 Wh` runtime / PWM economizer calculator |
| [`../tools/pcb-tactile-calc/index.html`](../tools/pcb-tactile-calc/index.html) | `G8` `DRV8873HPWPR` PCB copper-area / thermal-via solver (TI `SLVSET1`-calibrated) & `G11-FTO` strain-gauge / `LDT0-028K` `ISR_N` signal-chain calculator |

See [`../tools/README.md`](../tools/README.md) for usage notes.

---

## 4. Engineering, Bench & Legal Reference Docs

- [`rev3_simplification_and_audit.md`](rev3_simplification_and_audit.md) — **Rev 3.2 audited simplification log**: blind 4-expert adversarial audit closure (all 4 P0s + 5 P1s + 2 P2s fixed: direct `LH/RH Tr8×8` + `LM5UU`, press-brake `1T` turret U-yoke, cross-flow support-free `PETG` cowl w/ `90°` PCB, barbed `TPU` `F2` plug, and `qfrc_applied`-only backdrive observer).
- [`so101_dropin_sim_report.md`](so101_dropin_sim_report.md) — Rev 2.1 4-bar parallel-jaw `J6` drop-in verification against certified SO-101 scenes (`tool_insert spec00` zero-weld `PASS`, `10/10` guest CI tests), dual-encoder belt-slip/back-drive AI telemetry, and the **Rev 3 zero-compromise part-count reduction roadmap**.
- [`production_bench_deployment.md`](production_bench_deployment.md) — Rev 2 audited soup-to-nuts bench deployment guide: `4` mounting modes (dual C-clamps default + live MuJoCo proof), `3` power modes, single-cable PC/Jetson control, `tx101-doctor`, and full `114`-fastener / `11`-cable manifest ([`tx101_soup_to_nuts_manifest.json`](tx101_soup_to_nuts_manifest.json)).
- [`g3_readiness_packet.md`](g3_readiness_packet.md) — Executive summary of Draft PR #5, top verified engineering catches, `G0-IP` boundaries, and `G2–G15` physical exit criteria.
- [`bench_build_pack_g3_g15_g11.md`](bench_build_pack_g3_g15_g11.md) — First-dollar parallel `G3`+`G15` and `G11` bench bring-up & pass/fail tables before cutting full `G6` metal.
- [`g4_estop_brake_notes.md`](g4_estop_brake_notes.md) — `G4`/`B3` + `G2` dual-pole `P-2` E-stop topology, `SB115-105-G` exclusion, and exact `RL` spring-brake fast-decay flyback curves (`5.25×–7.08×` faster vs. bare diode).
- [`g15_chopper_electrical_notes.md`](g15_chopper_electrical_notes.md) — `G15` active brake-chopper `E96` divider tolerance (`±0.5% ref / ±0.1% R`), `HS25` pulse rating, `SMCJ26A` margin & downstream `G4`/`P-2` E-stop topology.
- [`g8_carrier_pcb_notes.md`](g8_carrier_pcb_notes.md) — `G8` 6-channel `DRV8873HPWPR` carrier PCB stackup (`4L 2oz 16v`, `≥ 26.42 cm²` still-air / `15.19 cm²` breeze), thermal via-farm, IPC-2221 widths, star-ground layout & camera-glare LED-shielding hygiene.
- [`g11_fto_signal_chain_notes.md`](g11_fto_signal_chain_notes.md) — `G11-FTO` distal-to-`J5` (`320.0°`) `P-4` daughter-PCB signal chain (`1,000 Ω` foil gauges, ratiometric 24-bit Σ-Δ ADC, `LDT0-028K` high-Z buffer & guard ring).
- [`g6_manufacturing_and_routing_notes.md`](g6_manufacturing_and_routing_notes.md) — `G6` hybrid manufacturing policy (`v1-Core` 100% zero-CNC default + `v1-Pro-Hubs` `0.10 mm` runout promotion gate), `J1`/`J5` hollow-shaft routing, `XT30` wrist quick-disconnect, & `TPU` pivot dust-boot clearances.
- [`sourcing_audit_draft.md`](sourcing_audit_draft.md) — Verified US sourcing matrix, zero-CNC alloy table, `G2–G15` closure checklists, and verbatim `DO-NOT-BUY` cross-check.
- [`ip_legal_and_fto_screening.md`](ip_legal_and_fto_screening.md) — Prior-art & IP/FTO screening (**not legal advice**), `G11` potted-barometer patent watch, `B6` OEM trademark boundary, and `CERN-OHL-P v2` evaluation note.
- [`../software/README.md`](../software/README.md) — Module index, LeRobot v3 telemetry contract, and safety supervisor docs.

---

## 5. Before Opening a PR (`G0-IP` & Quality Checklist)

1. **No active-patent mechanisms without FTO review** (keep potted `LPS28DFW` barometers labeled `EXPERIMENTAL_RESEARCH_ONLY_PENDING_FTO_COUNSEL`; default to `G11-FTO`).
2. **No proprietary OEM geometry or trade dress** (generic `XT60` carriers only; zero third-party autonomy trademarks).
3. **Permissive licenses & clean SPDX headers** (`Apache-2.0` / `MIT` / `BSD` / `CC BY 4.0`; zero `GPL`/`AGPL` runtime deps; zero binary CAD blobs or PDF datasheets in git).
4. **Honest labeling** (`sim-validated screening only` vs. `real-validated`; zero invented SKUs or prices; never imply ISO/FCC/CE/UL certification).
5. **Reproducible checks pass** (`pytest -v software/` green; CAD changes validated via OpenCASCADE B-Rep/DFM + rendered inspection).
6. **Clean diff** (zero personal paths, internal hostnames, or secrets).
