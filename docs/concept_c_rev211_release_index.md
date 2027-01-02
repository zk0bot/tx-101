# TX-101 Stage-2 `Concept C-Rev2.11` — Lifecycle Release Index (`SIM_SCREENING_ONLY`)

> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **Stage-1 Bench Order:** `GO_STAGE1_BENCH_ONLY` *(Founder `HOLD`, zero spend)* · **`mjEQ_WELD = 0`**
> **Scope:** Single-hub technical navigation index linking every verified CAD, coupled MuJoCo `4.2.0` physics, laser-DXF, CNC buy-to-fly DFM, COTS/ISO 13050/`G6` hardware kitting, umbilical harness, bench assembly, firmware commissioning, field maintenance, and zero-CDN offline HTML tool for Stage-2 **`Concept C-Rev2.11`** (`--variant c_rev211`, `L1 = 161.3 mm / L2 = 182.0 mm, R = 473.8 mm`, primary stock Gates GT3 `426-3MGT-15`). Compact-reach **`Concept C-Rev2.10`** (`--variant c_rev210`, `140.0 / 155.0 mm, R = 425.5 mm`) remains preserved bit-identically as the CLI default.

---

## 1. Verified Screening Snapshot (Primary JSON SSOT)

Every figure below is cross-checked by automated `pytest` assertions against the primary JSON artifacts in `simulation/` and `docs/` (`SIM_SCREENING_ONLY`; physical bench verification required to close `G2–G15`):

| Domain | Verified Metric (`Concept C-Rev2.11`) | Primary SSOT Record |
| :--- | :--- | :--- |
| **OCCT B-Rep Geometry** | **`99/99`** single-manifold solids (`87` unchanged, `11` modified, `1` new vs `C-Rev2.10`); **`39,825/39,825 = 0.0000 mm³`** across zero-pose, 3 gripper strokes, and 9 ROM sweeps; **`10.2440 kg`** exact CAD/physics mass (`10.2441 kg` per-part rounded schedule sum, `+86.8 g` vs `C-Rev2.10`) | [`cad/tx101_concept_c_rev2_dome_study.py`](../cad/tx101_concept_c_rev2_dome_study.py), [`docs/concept_c_rev211_part_schedule.json`](concept_c_rev211_part_schedule.json) |
| **Coupled Physics & ISO/TS 15066 `H3`** | `R = 473.8 mm`, coaxial coupling `c = 24/44 = 0.5455`; `500 g` at `65 °C` amb: `J2 3.801 N·m (82.3%)`, `J3 2.954 N·m (66.1%)`, `J4 0.882 N·m (78.1%)`; `SWB-01` brake FoS `2.84× / 3.72×`; steady `3MGT` FoS `1.63× / 2.13× / 2.13×`; `H3` `84.85 N` hand, `248.85 N` non-singular unreduced (`+30 N` margin vs `C-Rev2.10`'s `278.80 N`), `98.08 N` Z-pinch, `121.86 N` skull (`0.15 m/s` SLS); `J1` `1.10 s` motor cap (`83.9%`) / `>= 2.80 s` cubic SLS (`13.0%`) | [`simulation/concept_c_rev211_physics_results.json`](../simulation/concept_c_rev211_physics_results.json), [`docs/concept_c_rev2_stretch_trade_study.md`](concept_c_rev2_stretch_trade_study.md) |
| **Zero-Weld Benchmarks (`mjEQ_WELD = 0`)** | TRUE-`Ø272 mm` HF sweep: **`45/45 (100.0%)`** Mode A (`dx = 0 mm`) & **`66/66 (100.0%)`** Mode B (`dx = -80 mm`, `0` mid-rollout saucer hits across `111/111` clear episodes); `Wegiel Royal 30` chess: **`8/8 PASS`** (`64/64`-square workspace reach incl. lone `a8 r = 413.55 mm` roundtrip, `0.00 mm` neighbor shift on 6 crowded pieces, `4.73 s` mean cycle); Challenging suite: **`8/8 PASS`** (`0` welds, `0` saucer hits) | [`simulation/concept_c_rev211_hf_truecol_summary.json`](../simulation/concept_c_rev211_hf_truecol_summary.json), [`simulation/concept_c_rev211_wegiel30_parity_results.json`](../simulation/concept_c_rev211_wegiel30_parity_results.json), [`simulation/concept_c_rev211_challenging_tasks_results.json`](../simulation/concept_c_rev211_challenging_tasks_results.json) |
| **CNC Billet DFM & Laser DXFs** | **`34/34`** 3-axis CNC parts audited directly from live OCCT B-Rep (`938.51 cm³` part vol vs `9,542.45 cm³` naive billet = `8,603.94 cm³` waste); **`8`** shell/contoured parts account for **`93.6%` (`8,049.23 cm³`)** of all billet waste; **`9/9`** flat-plate 6061-T6 laser DXFs (`< 0.01%` vol parity) nested onto **`4/4`** zero-overlap gauge sheets | [`docs/concept_c_rev211_part_schedule.json`](concept_c_rev211_part_schedule.json), [`docs/concept_c_rev211_manufacturing_schedule.md`](concept_c_rev211_manufacturing_schedule.md), [`cad/tx101_concept_c_rev211_laser_dxfs.py`](../cad/tx101_concept_c_rev211_laser_dxfs.py) |
| **COTS, ISO 13050 Belts & `G6` Kitting** | **`46/46`** modeled COTS (`5,511.68 g`); **`3/3`** ISO 13050 short-mountable Gates GT3 belts (`414-3MGT-09`, `360-3MGT-09`, `426-3MGT-15`); **`99`** fasteners + `24` dowels/bearings/E-clips/TIM/seals = **`123` net pcs/arm + `+59` spares = `182` bench kit pcs across `19` unique bins** (zero fabricated distributor quotes) | [`docs/concept_c_rev211_hardware_kit.json`](concept_c_rev211_hardware_kit.json), [`docs/concept_c_rev211_hardware_kit.md`](concept_c_rev211_hardware_kit.md) |
| **Umbilical Harness & RS-485 Bus** | **`11`** circuits (`J1` stationary base excluded from rotary corridors); Corridor A (`Ø36.0 mm` spindle): **`10.14%`** fill (`10` circuits / `19` elements, `14.33 mm` OD); Corridor B (`Ø16.0 mm` EPDM grommet): **`31.75%`** fill (`6` circuits / `9` elements, `11.27 mm` OD, `< 40%`); max `65 °C` voltage drop **`0.44%`** (`< 3%`); `2 Mbaud / 1 kHz` RS-485 **`36.0%`** (4-enc) / **`54.01%`** (6-enc); **`7/7`** invariants PASS | [`docs/concept_c_rev211_harness_and_umbilical_spec.json`](concept_c_rev211_harness_and_umbilical_spec.json), [`docs/concept_c_rev211_harness_and_umbilical_spec.md`](concept_c_rev211_harness_and_umbilical_spec.md) |
| **Assembly, Commissioning & Field Service** | **`99/99`**-part 6-stage bench build sequence (`12+37+14+12+24 = 99` parts, `123` unmodeled pcs/arm); **`10/10`** machine-checked firmware torque/SLS/brake/gate invariants across `5` bench gate blocks (`G2–G15`); `6` modular field-service procedures + `19`-bin spare-parts schedule with `BENCH_TBD` wear triggers | [`docs/concept_c_rev211_assembly_runbook.md`](concept_c_rev211_assembly_runbook.md), [`docs/concept_c_rev211_commissioning_contract.md`](concept_c_rev211_commissioning_contract.md), [`docs/concept_c_rev211_maintenance_and_spares.md`](concept_c_rev211_maintenance_and_spares.md) |

---

## 2. Complete 9-Stage Lifecycle Artifact Map

| Stage | Purpose | Generators / Runners | Primary Data & Specs |
| :--- | :--- | :--- | :--- |
| **1. Architecture & Supply Chain** | USMCA zero-REE ferrite drives (`ADR-007`), Concept C v1 falsification, Round-10 `C-Rev2.10` & Round-11 R2 `C-Rev2.11` blind panel sign-offs | — | [`docs/us_sourced_drives_trade_study.md`](us_sourced_drives_trade_study.md), [`docs/concept_c_panel_audit.md`](concept_c_panel_audit.md), [`docs/concept_c_rev2_panel_audit.md`](concept_c_rev2_panel_audit.md), [`docs/concept_c_rev2_stretch_trade_study.md`](concept_c_rev2_stretch_trade_study.md) |
| **2. Parametric B-Rep CAD & Mesh Export** | `99`-solid OpenCASCADE B-Rep (`--variant c_rev211`), zero-clash ROM verification, out-of-git URDF/MJCF/STL/STEP release exporter, & non-destructive live OCCT proof of all `3` Pre-G6 CAD revisions (`S4B_1`, `S4B_2`, `S3` + `f_sh_x0 = 54.0 mm`) | [`cad/tx101_concept_c_rev2_dome_study.py`](../cad/tx101_concept_c_rev2_dome_study.py), [`cad/export_concept_c_rev2_release_pack.py`](../cad/export_concept_c_rev2_release_pack.py), [`cad/tx101_concept_c_rev211_pre_g6_verify.py`](../cad/tx101_concept_c_rev211_pre_g6_verify.py) | [`docs/concept_c_rev26_g6_detail_pack.md`](concept_c_rev26_g6_detail_pack.md), [`docs/concept_c_rev211_pre_g6_cad_verification.md`](concept_c_rev211_pre_g6_cad_verification.md), [`docs/concept_c_rev211_pre_g6_cad_verification.json`](concept_c_rev211_pre_g6_cad_verification.json) |
| **3. Coupled MuJoCo `4.2.0` Physics & Benchmarks** | Coupled coaxial tendon physics, 6-pose ISO/TS 15066 `H3`, `Wegiel Royal 30` (`8/8`), Challenging suite (`8/8`), TRUE-`Ø272 mm` HF (`45/45` & `66/66`) | [`simulation/tx101_concept_c_rev2_physics_audit.py`](../simulation/tx101_concept_c_rev2_physics_audit.py), [`simulation/tx101_concept_c_rev210_wegiel30_parity.py`](../simulation/tx101_concept_c_rev210_wegiel30_parity.py), [`simulation/tx101_concept_c_rev211_challenging_tasks.py`](../simulation/tx101_concept_c_rev211_challenging_tasks.py) | [`simulation/concept_c_rev211_physics_results.json`](../simulation/concept_c_rev211_physics_results.json), [`simulation/concept_c_rev211_wegiel30_parity_results.json`](../simulation/concept_c_rev211_wegiel30_parity_results.json), [`simulation/concept_c_rev211_challenging_tasks_results.json`](../simulation/concept_c_rev211_challenging_tasks_results.json), [`simulation/concept_c_rev211_hf_truecol_summary.json`](../simulation/concept_c_rev211_hf_truecol_summary.json), [`docs/concept_c_rev26_hf_dropin_screening.md`](concept_c_rev26_hf_dropin_screening.md) |
| **4. Manufacturing Schedule, CNC BTF, Laser DXFs, RFQ & Stack-Up** | `99/99`-part make/buy schedule, `C-Rev2.10` diff, `34/34` live CNC billet buy-to-fly waste audit, `9/9` flat-plate + `4/4` nested laser DXFs, `55`-part first-article RFQ/CMM pack, & `16`-chain ISO 286-2/492/13050 tolerance stack-up audit (`13` PASS + `3` quantified `G6_CAD_ACTION_REQUIRED` pre-machining fixes) | [`cad/tx101_concept_c_rev211_bom_manifest.py`](../cad/tx101_concept_c_rev211_bom_manifest.py), [`cad/tx101_concept_c_rev211_laser_dxfs.py`](../cad/tx101_concept_c_rev211_laser_dxfs.py), [`cad/tx101_concept_c_rev211_rfq_pack.py`](../cad/tx101_concept_c_rev211_rfq_pack.py), [`software/tx101_concept_c_rev211_tolerance_stackup.py`](../software/tx101_concept_c_rev211_tolerance_stackup.py) | [`docs/concept_c_rev211_part_schedule.json`](concept_c_rev211_part_schedule.json), [`docs/concept_c_rev211_manufacturing_schedule.md`](concept_c_rev211_manufacturing_schedule.md), [`docs/concept_c_rev211_rfq_pack.json`](concept_c_rev211_rfq_pack.json), [`docs/concept_c_rev211_rfq_pack.md`](concept_c_rev211_rfq_pack.md), [`docs/concept_c_rev211_tolerance_stackup.json`](concept_c_rev211_tolerance_stackup.json), [`docs/concept_c_rev211_tolerance_stackup.md`](concept_c_rev211_tolerance_stackup.md) |
| **5. COTS, ISO 13050 Belts & `G6` Kitting** | `46/46` modeled COTS rollup, live-CAD ISO 13050 short-belt mountability proof, `19`-bin fastener/dowel/bearing/TIM/seal kitting manifest | [`cad/tx101_concept_c_rev211_hardware_kit.py`](../cad/tx101_concept_c_rev211_hardware_kit.py) | [`docs/concept_c_rev211_hardware_kit.json`](concept_c_rev211_hardware_kit.json), [`docs/concept_c_rev211_hardware_kit.md`](concept_c_rev211_hardware_kit.md) |
| **6. Cable Harness, Umbilical Fill & RS-485 Audit** | `11`-circuit harness schedule, `Ø36.0 mm` spindle & `Ø16.0 mm` EPDM grommet fill math, `65 °C` `24 V` voltage drop, `2 Mbaud / 1 kHz` RS-485 timing | [`software/tx101_concept_c_rev211_harness_audit.py`](../software/tx101_concept_c_rev211_harness_audit.py) | [`docs/concept_c_rev211_harness_and_umbilical_spec.json`](concept_c_rev211_harness_and_umbilical_spec.json), [`docs/concept_c_rev211_harness_and_umbilical_spec.md`](concept_c_rev211_harness_and_umbilical_spec.md) |
| **7. Bench Assembly Runbook** | Step-by-step `99/99`-part 6-stage assembly, belt routing, eccentric tensioning, `f_cross_tie` alignment, and stage exit gates | — | [`docs/concept_c_rev211_assembly_runbook.md`](concept_c_rev211_assembly_runbook.md) |
| **8. Firmware Limits, ZVD Belt-Flex Control, Bench Grader & `G2–G15` Cards** | Machine-readable hot continuous torque caps, `J1` slew policies (`1.10 s` / `2.80 s` cubic / `3.50 s` quintic), `2.5°` coaxial slip observer, `SWB-01` brake, **Singer-Seering ZVD + `AMT212D-V` belt-flex feedforward (`8/8` PASS, `>99%` droop & `84.6% J3 / 78.8% J2` SLS ringing reduction, `K_θ,J3 >= 94.1 N·m/rad` `G2/G3` floor, `BENCH_TBD`)**, & strict anti-spoofing physical bench grader / test cards | [`software/tx101_concept_c_rev211_commissioning_contract.py`](../software/tx101_concept_c_rev211_commissioning_contract.py), [`software/tx101_zvd_belt_flex_control.py`](../software/tx101_zvd_belt_flex_control.py), [`software/tx101_concept_c_rev211_bench_grader.py`](../software/tx101_concept_c_rev211_bench_grader.py) | [`docs/concept_c_rev211_commissioning_contract.json`](concept_c_rev211_commissioning_contract.json), [`docs/concept_c_rev211_commissioning_contract.md`](concept_c_rev211_commissioning_contract.md), [`docs/concept_c_rev211_zvd_belt_flex_study.json`](concept_c_rev211_zvd_belt_flex_study.json), [`docs/concept_c_rev211_zvd_belt_flex_study.md`](concept_c_rev211_zvd_belt_flex_study.md), [`docs/concept_c_rev211_bench_test_cards.md`](concept_c_rev211_bench_test_cards.md), [`docs/po_readiness_tracker.json`](po_readiness_tracker.json) |
| **9. Maintenance, Spares, Offline Tools & CI Gate** | Field service procedures, `19`-bin spare kit (`BENCH_TBD` wear triggers), zero-CDN interactive HTML explorers, bench dashboard & Pre-G6/harness inspector, pytest & branch hygiene verifier | [`cad/build_rev211_bom_explorer.py`](../cad/build_rev211_bom_explorer.py), [`cad/build_rev211_coax_inspector.py`](../cad/build_rev211_coax_inspector.py), [`cad/build_rev211_bench_dashboard.py`](../cad/build_rev211_bench_dashboard.py), [`cad/build_rev211_g6_harness_inspector.py`](../cad/build_rev211_g6_harness_inspector.py), [`software/test_tx101_concept_c_rev2.py`](../software/test_tx101_concept_c_rev2.py), [`software/verify_tx101_branch.py`](../software/verify_tx101_branch.py) | [`docs/concept_c_rev211_maintenance_and_spares.md`](concept_c_rev211_maintenance_and_spares.md), [`tools/rev211-bom-explorer/index.html`](../tools/rev211-bom-explorer/index.html), [`tools/rev211-coax-inspector/index.html`](../tools/rev211-coax-inspector/index.html), [`tools/rev211-bench-dashboard/index.html`](../tools/rev211-bench-dashboard/index.html), [`tools/rev211-g6-harness-inspector/index.html`](../tools/rev211-g6-harness-inspector/index.html), [`tools/README.md`](../tools/README.md) |

---

## 3. One-Command Independent Reproduction Playbook

All binary CAD deliverables (`.stl`, `.step`, `.dxf`) are generated **outside git** on demand from the deterministic Python scripts in `cad/`, keeping `zk0bot/tx-101` free of binary blobs:

```bash
# 1. Verify repository hygiene, relative links, zero-CDN tools, and zero binary blobs (6/6 PASS)
python software/verify_tx101_branch.py

# 2. Run the live OCCT B-Rep, DXF, kitting, harness, commissioning, HTML, and release-index parity test
pytest -q software/test_tx101_concept_c_rev2.py -k "99part"

# 3. Run the complete software + physics regression suite
pytest -q software/

# 4. Regenerate the 111-file URDF + MJCF + link/part STLs + STEP release pack outside git
python cad/export_concept_c_rev2_release_pack.py \
  --variant c_rev211 --out /tmp/tx101_c_rev211_pack \
  --with-link-meshes --with-parts --with-step

# 5. Regenerate all 9 flat-plate + 4 zero-overlap gauge-nested laser DXFs outside git
python cad/tx101_concept_c_rev211_laser_dxfs.py \
  --variant c_rev211 --out /tmp/tx101_c_rev211_dxfs

# 6. Re-verify deterministic JSON/Markdown/HTML generators (must produce zero git diff)
python cad/tx101_concept_c_rev211_bom_manifest.py
python cad/tx101_concept_c_rev211_rfq_pack.py
python cad/tx101_concept_c_rev211_hardware_kit.py
python cad/build_rev211_bom_explorer.py
python cad/build_rev211_coax_inspector.py
python cad/build_rev211_bench_dashboard.py
python cad/build_rev211_g6_harness_inspector.py --check
python software/tx101_concept_c_rev211_commissioning_contract.py
python software/tx101_zvd_belt_flex_control.py --check
python software/tx101_concept_c_rev211_harness_audit.py
python software/tx101_concept_c_rev211_tolerance_stackup.py
python software/tx101_concept_c_rev211_bench_grader.py --write-cards
```

---

## 4. Physical Gate Closure Roadmap & Hard Release Fences

1. **Stage-1 Hardware Bench (`GO_STAGE1_BENCH_ONLY` — Currently on Founder `HOLD`):** Zero purchases, zero checkout, and zero supplier outreach are permitted until the founder lifts the Stage-1 hold ([`docs/stage1_bench_cart_verified.md`](stage1_bench_cart_verified.md), [`docs/po_readiness_tracker.json`](po_readiness_tracker.json)).
2. **Stage-2 Physical Closure Sequence (`G2–G15 OPEN`, `stage2_full_metal_ready = false`):**
   - **Pre-PO (`G6` & COO):** Obtain written factory COO and custom `>= 32 mm` rear-shaft drawings for USMCA `AMETEK Pittman 14203 + PLG52`, `SWB-01`, `J4–J6` gearmotors, `AMT212D-V`, and PCBA; lock machined drawings from [`docs/concept_c_rev26_g6_detail_pack.md`](concept_c_rev26_g6_detail_pack.md).
   - **Bench Subsystems (`G2`, `G3`, `G4`, `G5`, `G8`, `G10`, `G15`):** Close belt tooth-ratcheting and `Ø18.0 mm` backside roller tracking (`426-3MGT-15`), `DRV8873H` + `28–30 V` active brake chopper, `34.3 W` dome & `1.2 W` `J6` thermal soaks, and `SWB-01` `24 V` battery-backed manual release per [`docs/concept_c_rev211_commissioning_contract.md`](concept_c_rev211_commissioning_contract.md).
   - **System Integration & Safety (`G9`, `G11`, `G12`, `G13`, `G14`):** Close hardware PL d SLS/STO (`0.40 / 0.15 m/s` zones, `>= 2.80 s` cubic `J1` slew), `2.5°` coaxial slip observer, `G11-FTO` foil strain-gauge tactile calibration (`LPS28DFW` remains lab-only), and empirical endurance intervals replacing every `BENCH_TBD` placeholder in [`docs/concept_c_rev211_maintenance_and_spares.md`](concept_c_rev211_maintenance_and_spares.md).
3. **Zero Silent Promotion:** `Concept C-Rev2.10` (`--variant c_rev210`) remains the repository default CAD variant until physical bench results and maintainer sign-off promote `Concept C-Rev2.11`.
