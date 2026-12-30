# TX-101 — Mid-Sprint `G3`-Readiness Executive Packet (Draft PR #5)

> **Status: `PRE_G3_PROTOTYPE_READY_FOR_BENCH` — NOT a build release.**
> Physical validation gates **`G2`–`G15`** remain **`OPEN`**. Every metric below is **`SIM_SCREENING_ONLY`**, generated with permissive open-source kernels (`build123d 0.12.0`, OpenCASCADE, `ezdxf 1.4.4`, `MuJoCo 4.2.0`, `pytest 9.2.0`), **zero binary CAD blobs in git**, **zero external CDN URLs**, and **zero invented SKUs or prices**. Experimental open-source hardware — not ISO/FCC/CE/UL certified.
>
> **How to start in 60 seconds:** See [`contributor_quickstart.md`](contributor_quickstart.md).

---

## 1. Snapshot of Verified Prototype Assets

| Layer | Count | Key Verification Result | Entry Point |
|---|---:|---|---|
| **Zero-CNC CAD scripts (+ optional CNC hubs)** | **`11`** | **`9/9` nested flat DXFs (`12` inst, `+0.01%–+0.11%`)**; single `12×24 in` `0.187"` `6061-T6` blank (**`51.41%` / `72.81%`**, `1,225.0 g`) + `12×12 in` `0.100"` `5052-H32` (**`6.77%` / `55.35%`**, `42.8 g`); **`0.0 mm³` overlap** across checked assemblies (incl. `35.93 g` PETG `G10` witness gauge, `11.43 g` `F2` cover/gasket, `35.06°` anti-trap skirt & `2` optional drop-in `2.5D` CNC H7 hubs) | [`../cad/README.md`](../cad/README.md) |
| **Software & safety modules** | **`25`** (+ `26` tests) | **`124/124` `pytest` PASS (`~1.75 s`)**, **`7/7`** one-command guest verifier (`verify_tx101_branch.py --with-pytest`, `62/62` Apache-2.0 SPDX), end-to-end `MuJoCo 4.2.0 → EQG → EpisodeBenchMeta` test (`test_tx101_e2e_episode.py`), non-blocking off-box telemetry spool (`tx101_telemetry_spool.py`), `G13` `J6-LS` lead-screw trade study (`tx101_gripper_trade_study.py`), **`80/80`** multi-fault soak events PASS, **`10/10`** commissioning CLI (`4.8 ms`), `0 W` dark-park, born-compliant `EpisodeBenchMeta` w/ explicit SI `units`, `export_outcome_blind_bundle()` SHA-256, camera beat-age percentiles & `target_error_applicable` gating, pure stdlib at import (`mujoco` optional) | [`../software/README.md`](../software/README.md) |
| **Offline browser tools** | **`6`** | **`6/6` `ZERO_EXTERNAL_URLS`**, single-file HTML5 (`zk0.bot`, Apache-2.0), exact Python/Node parity on `chopper-calc`, `brake-power-calc` & `pcb-tactile-calc` | [`../tools/README.md`](../tools/README.md) |
| **Engineering & legal docs** | **`10`** | `G0-IP` patent screening, `G4`/`G6`/`G8`/`G15`/`G11-FTO` specs (incl. hybrid CNC/zero-CNC, hollow-shaft `J1`/`J5`, `XT30` & `TPU` dust-boot clearances), US sourcing matrix, first-dollar bench pack | [`contributor_quickstart.md`](contributor_quickstart.md) |

---

## 2. Top Verified Engineering Catches (Already Priced Into Design)

| Area | Catch Found in Screening / Audit | Recommended Action / Fix |
|---|---|---|
| **`G15` Brake Chopper** | `±1%` ref + `±1%` divider collides with `SMCJ26A` `VBR_min = 28.9 V` (`29.058 V`, `-0.158 V`) | Mandate **`±0.5%` ref + `±0.1%` E96 resistors** (`102 kΩ / 10.0 kΩ / 1.02 MΩ` → `[28.058, 28.443] V`, `+0.457 V` margin) & keep `C_bus`/`HS25`/`SMCJ26A` **downstream of K1 (`P-2`)** — [`g15_chopper_electrical_notes.md`](g15_chopper_electrical_notes.md) |
| **`G4` / `B3` Spring Brakes** | Bare `0.7 V` freewheel diode drags release **`5.25×`–`7.08×` slower** (`18.56 ms` @ `6 W, 0.5 H`; `49.49 ms` / `12.01 mm` free-fall @ `8 W, 1.0 H`) | Mandate **`24 V` Zener/TVS + diode** (`24.7 V`, `V_sw = 48.7 V`, `62.0%` clamp energy) on dedicated K1 **Pole 2** (never back-fed by `C_bus`) — [`g4_estop_brake_notes.md`](g4_estop_brake_notes.md) |
| **`B6` / `G2` Runtime** | Full-DC `6–8 W` spring brakes (`12–16 W`) + motion miss `3.7–5.2 h` on `129.6 Wh` (`3.24 h` nom / `2.64 h` heavy) | Confirm **PWM brake economizer** rating in `G2` datasheet (`3.81 h` nom / `+0.57 h` gain) or run wall-powered — [`../software/tx101_power_budget.py`](../software/tx101_power_budget.py) |
| **`G13` Mass Rollup & `J4` Delta** | Moving `J2–J6` additions (`+134.15 g`: `G9` EPDM, `F2` cover, `G11-FTO`, wrist-cam) push full-dress `500 g` reach to **`J2 = 4.024 N·m` (`85.3%` of `4.72` cont.)**, **`J3 = 2.589 N·m`**, **`J4 = 1.183 N·m`** (`< 1e-5 N·m` MuJoCo `4.2.0` parity) | Enforce strict moving-link mass budget (`14.7%` `J2` margin); size `G13` `J4` against `≥ 1.183 N·m` static / `≥ 1.771 N·m` lift (`+120°` clevis boosts IK **`0.75 → 0.8125`**) — [`../software/tx101_mass_rollup.py`](../software/tx101_mass_rollup.py), [`../software/tx101_wrist_screening.py`](../software/tx101_wrist_screening.py) |
| **`G8` Driver Thermal & PCB** | `RθJA = 35.0 °C/W` @ `3 A / 55 °C` breaches `125 °C`; compact **`18 cm²`/driver** still-air fails even on `4L 2oz 16v` (`45.68 °C/W`, `34.72 °C/W` conv. floor); continuous stall cooks PMDC winding (`248–278 °C`) | Use **`4L 2oz 16v` (`≥ 26.42 cm²`, target `30 cm²` on `J2/J3`)** or `~1 m/s` breeze (`15.19 cm²` min) + dynamic `G8` derating (`2.951 A`) + **`3.0 s` stall-timeout** — [`g8_carrier_pcb_notes.md`](g8_carrier_pcb_notes.md), [`../software/tx101_pcb_thermal_audit.py`](../software/tx101_pcb_thermal_audit.py) |
| **`G11-FTO` Signal Chain** | Unbuffered `50–100 pF` cable across `J5` (`320.0°`) loses `9.4–21.3%` of piezo signal; BJT `50 nA` adds `500 mV` offset; `1 MΩ` bleed misses weak slow taps | Mount distal-to-`J5` daughter PCB (`P-4`) with CMOS/JFET buffer (`10 pA` = `0.100 mV`), **`1,000 Ω`** foil gauges (`~2.86×` less heating vs `350 Ω`), ratiometric 24-bit Σ-Δ ADC, & `10–22 MΩ` bleed (**`0.100/0.235 ms` `ISR_N` trip**) — [`g11_fto_signal_chain_notes.md`](g11_fto_signal_chain_notes.md), [`../software/tx101_fto_signal_chain.py`](../software/tx101_fto_signal_chain.py) |
| **`G6` Sheet-Metal & Fasteners** | Caught & fixed `base_turret_plate` clamp-slot overlap, missing DXF notch/tabs, `g11` mold `0.485 mm` thin pin wall, tensioner `M8` locknut slot, `F2` belt-cover witness-hole clip (`+0.50 mm` clear @ `71.40 mm`), & base-skirt lap/gable bugs | All `10` CAD scripts clean (`0.0 mm³` overlap, `0.0 mm²` overhang on FDM kits); **`M3 × 10 mm` SHCS + `DIN 985`** on `0.100"` joints (**`M3 × 12 mm`** on `6.68 mm` `F2` gasketed cover stack) — [`../cad/README.md`](../cad/README.md) |
| **`G6` / `G10` Tolerance Stack-Up** | Press-brake drift (`±0.25 mm/flange`) overflowed `j4_bridge_in_clevis` (`WC [-0.733, +1.333] mm`); `f2_cover` `M3×10` fails (`-1.18 mm`) & `M3×12` sits at `WC +0.16 mm`; `j2_cheek` witness (`r=20 mm`) hit **`1.088° > 1.0°`**; raw laser bores miss ISO H7 | **CAD catches closed:** `j4_bridge_fit_clear_mm` widened `0.15 → 0.55 mm/side` (`41.82 mm` outer, **`WC +0.067 mm`**); `j2_witness_y_mm` moved `50 → 53 mm` (`R=23.0 mm`, **`0.947° ≤ 1.0°` WC** coupled across 3D/DXF/jig); **`M3×12`** (or `M3×14` w/ 2nd washer), ream/retaining-compound `6808`/`F688` — [`../software/tx101_tolerance_stackup.py`](../software/tx101_tolerance_stackup.py) |
| **`G13` `J6-LS` Lead-Screw Option** | Screened commodity `Tr8×8` / `Tr8×2` / `M5` + POM nut + `AS5600` vs RC2 planetary revolute (`η=0.78`) | Keep planetary revolute default; **`j6_ls_tr8x8_pom` is a valid modular alternate** (`λ=19.99°`, **backdrivable dusty `μ=0.25`**, `η=66.1%`, `0.875 s` close, `-0.0669 N·m` `J4` torque); self-locking `Tr8×2`/`M5` gain only `+0.225 h` while blinding `IPROPI`; `J1–J5` all rejected — [`../software/tx101_gripper_trade_study.py`](../software/tx101_gripper_trade_study.py) |
| **`G7` Dark Park, Spool & Blind Audit** | Real tabletop runs hit base-flange object traps, dusk LED/servo-horn false faces, dark frames, chunk-end leaks (`action_is_pad=False`), off-box mirror timeouts (`rc=30`), `30 fps` vs `20 Hz` camera beat-age spikes, & builder-verdict confirmation bias / unit drift | Snap-on `35.06°` anti-trap skirt (`0.0 g` moving), rear-baffled LEDs (`g8_carrier_pcb_notes.md` §5.6), **`LowLightBrakeParkStateMachine`** (`0 W` park + `AMT21` sunrise check), **`tx101_telemetry_spool.py`** (bounded ring buffer preserving fault frames under `rc=30` timeouts w/ `mirror_degraded` latch), **`validate_segment_chunk_boundaries()`**, & born-compliant **`validate_episode_bench_meta()`** (`CC BY 4.0`, SI `units`, **`export_outcome_blind_bundle()`** SHA-256, `p50`/`p95`/`max` + dup-frame stats, `target_error_applicable` gating) — [`../software/tx101_dataset_guard.py`](../software/tx101_dataset_guard.py), [`../software/tx101_telemetry_spool.py`](../software/tx101_telemetry_spool.py) |
| **`G7` Mechanical Eval & Guest Repro** | Unilateral tip-brushes, closed-empty pinches, pre-reset baselines, hardcoded slab bounds, & empty hovers over soft targets can false-PASS evals | **`tx101_eval_predicates.py`** (5 MuJoCo `4.2.0` invariants: bilateral jaw + opening floor, post-`s0` `mj_forward` baseline, dynamic `model.geom_size` bounds, `≤ 25 mm` soft-target active retention, `≥ 0.30 s` post-settle + `≤ 2%` FP / `≤ 5%` FF calibration) + **`verify_tx101_branch.py`** (`7/7 PASS`) — [`../software/tx101_eval_predicates.py`](../software/tx101_eval_predicates.py), [`../software/verify_tx101_branch.py`](../software/verify_tx101_branch.py) |
| **`G12` Keep-Out & Escape** | Straight-line retract from `(1.0, 0.0, 0.0)` clips deck; unguarded `cab_*` + `wrist_cam_col` hit `22.87%` of poses | Default-on `enforce_g12_keepout=True` (**`58.6×` reduction**) + **`TX101Robot.retract_safely()`** monotonic escape (`80/80` soak PASS) — [`../software/tx101_collision_audit.py`](../software/tx101_collision_audit.py) |
| **`G10` `RS-485` Bus Bandwidth** | `115.2 kbaud` fails `1 kHz` polling (`88.63%` `3`-enc / `177.26%` `6`-enc; `0` retries) | Mandate **`2.0 Mbaud`** (`15.0%` `3`-enc, `30.0%` `6`-enc, **`54.0%`** conservative `50 µs` turnaround) + 14-bit parity check — [`../software/tx101_rs485_budget.py`](../software/tx101_rs485_budget.py) |
| **`G9` `m_eff(q)` Speed Gate** | `SUPERVISED_FAST` (`5.4 rad/s`) hits **`335.2 N > 280 N`** on unpadded hand strikes (`257.1 N` chest) | Keep `COLLABORATIVE` (`1.4 rad/s`: `66.6 N` chest / `86.9 N` hand) default; lock `SUPERVISED_FAST` behind `acknowledge_g9_bench_passed=True` — [`../software/tx101_iso15066_audit.py`](../software/tx101_iso15066_audit.py) |

---

## 3. `G0-IP` Legal & Freedom-to-Operate Boundary (**Not Legal Advice**)

- **Default commercial-safe tactile path:** **`G11-FTO`** (1938 public-domain foil strain-gauge flexure + passive unpotted silicone waffle pad + `LDT0-028K` piezo ISR).
- **Quarantined pending FTO counsel:** Potted `LPS28DFW` barometric MEMS pads (`US9625333B2`, `US10488284B2`, `US11137311B2`, `US9080918B2`) remain strictly **`EXPERIMENTAL_RESEARCH_ONLY_PENDING_FTO_COUNSEL`**.
- **Battery dock (`B6`):** Generic blank **`XT60`** carrier only — zero proprietary OEM tool-battery latch/contour/trade-dress geometry.
- **Terminology & licensing:** **"Autonomous Personal Robots"** (zero third-party autonomy trademarks); permissive `Apache-2.0` / `MIT` / `BSD` / `CC BY 4.0` stack only. Full review: [`ip_legal_and_fto_screening.md`](ip_legal_and_fto_screening.md).

---

## 4. Critical-Path Execution Order (Physical Gates `G2`–`G15`)

Follow [`bench_build_pack_g3_g15_g11.md`](bench_build_pack_g3_g15_g11.md) before cutting full `G6` aluminum:

| Step | Gates | Physical Exit Evidence Required |
|---:|---|---|
| **1** | **`G3` + `G15`** *(Critical Path #1)* | Single-axis rig (`tx101_g3_bench_rig.py`): 4-wire Kelvin `R`, `Ke`, `I₀`, `45 °C` winding soak, gearhead backlash (`P-5`), scope proof `V_bus < 33.0 V` on E-stop & `< 5%` hot-swap droop |
| **2** | **`G11` / `G11-FTO`** *(Parallel)* | Dead-weight calibration (`0.05–15 N` via `tools/tactile-cal/index.html`), measured `α`/`k`/`μ`, `1 ms` piezo ISR stop, `≥ 60` consecutive zero-fracture egg grasps |
| **3** | **`G2` + `G4` + `G10`** | Non-PM spring-applied brake datasheet + `≤ 5.0°` drop-sag scope shot (`G2`); in-stock dual-channel force-guided safety relay (`SB115-105-G` excluded, `G4`); `AMT21` stock check + `J4–J6` encoder freeze (`G10`) |
| **4** | **`G8` + `G13` + `G6`** | `DRV8873HPWPR` `RθJA ≤ 35 °C/W` PCB layout & stock (`G8`); `J4–J6` SKUs + `45 °C` soaks + dual force band (`G13`); final SendCutSend DXF/STEP quotes (`G6`) |
| **5** | **`G9` + `G12` + `G14` + `G7`** | `≥ 1 kHz` compliant-proxy impact test before unlocking `> 1.4 rad/s` (`G9`); weighed `HTD-3M-324` `λ`, logged `T0`, injected-slip quarantine (`G12`); assembly-complete MuJoCo sign-off (`G14`); real LeRobotDataset v3.0 capture & GR00T conversion (`G7`) |

---

## 5. Known Open Repo Dependencies (Awaiting Upstream Review)

- **PR #4 merge:** Once PR #4 merges to `main`, Draft PR #5 can be rebased cleanly onto `main` and `README.md` / `CHECKPOINT.md` synchronized.
- **`simulation/spot_t3t5.py`:** Imports missing `run_exam.py` helper (tracked for integration once upstream delivers helper or PR #4 lands).
- **`simulation/gen_rc2_xml.py`:** References excluded `assembly_model.xml` (documented upstream; not modified on Draft PR #5).
