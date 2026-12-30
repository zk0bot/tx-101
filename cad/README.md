# TX-101 RC2 — Parametric Gate `G6` Sheet-Metal & Tooling CAD (Pre-`G3` Draft)

> **Status: `PRE_G3_PARAMETRIC_DRAFT` — DO NOT cut production metal yet.**
> Motor bolt patterns, rear-shaft brake stack-ups, and final bearing seats remain **OPEN** behind Gates **`G2`**, **`G3`**, and **`G13`** (see [`../DESIGN.md`](../DESIGN.md) and [`../BOM.md`](../BOM.md)). This script exists so builders and reviewers can iterate on sheet-metal DFM, assembly clearances, and garage-founder fixtures immediately using only permissive open-source Python CAD (`build123d` / Apache-2.0).

---

## 1. Generate All `.STEP`, `.STL`, `.DXF` & Metrology Exports

No binary CAD blobs are committed to git. Generate them locally into any temporary directory:

```sh
pip install "build123d==0.12.0" "ezdxf==1.4.4" "trimesh==5.1.1" "manifold3d==3.5.4"
python cad/tx101_rc2_g6_proto.py --out /tmp/tx101_g6_out
```

Outputs include per-part `.step` and `.stl`, assembled `tx101_g6_proto_assembly.step`, two flat laser-cut `.dxf` outlines (`flat_6061_base_turret_plate.dxf`, `flat_6061_turret_side_plate.dxf`), and `metrology_report.json`.

---

## 2. Verified Alloys, Gauge Rules & OpenCASCADE Metrology

Strictly aligned with `DESIGN.md` §1 (`F1`) and `analysis/supply-chain.md` (zero CNC billet milling):

| Part | Alloy / Process | Gauge (mm) | Valid B-Rep | Volume (`mm³`) | Est. Mass (`g`) | BBox (`mm`) |
|---|---|---:|---|---:|---:|---|
| `base_turret_plate_6061` | `6061-T6` flat laser-cut (no bends, `HS25` dump-resistor holes, `70°/110°/250°/290°` clamp slots) | `4.75` (`0.187"`) | PASS | `50,063.1` | `135.2` | `130.0 × 129.72 × 4.75` |
| `turret_side_plate_6061` (×2) | `6061-T6` flat laser-cut (no bends) | `4.75` (`0.187"`) | PASS | `47,747.6` | `128.9` ea | `92.0 × 122.8 × 4.75` |
| `upper_arm_u_channel_5052` | `5052-H32` press-brake bent (`r_in = 2.54 mm = 1.0t`) | `2.54` (`0.100"`) | PASS | `36,647.3` | `98.2` | `152.0 × 48.0 × 32.0` |
| `forearm_u_channel_5052` | `5052-H32` press-brake bent (`r_in = 2.54 mm = 1.0t`) | `2.54` (`0.100"`) | PASS | `31,624.7` | `84.8` | `171.0 × 37.0 × 28.0` |
| `front_cam_bracket_12deg_5052` | `5052-H32` bent (`12.0°` down-tilt) | `2.54` (`0.100"`) | PASS | `8,180.4` | `21.9` | `42.0 × 36.0 × 57.6` |
| `j4_wrist_clevis_120deg_5052` | `5052-H32` bent (`+120°` inward pitch relief, M3 cap holes) | `2.54` (`0.100"`) | PASS | `11,411.9` | `30.6` | `52.0 × 48.0 × 28.0` |
| `j4_dorsal_bridge_cap_5052` | `5052-H32` bent (inner inverted-U bridge, `0.15 mm`/side slip-fit) | `2.54` (`0.100"`) | PASS | `3,071.0` | `8.2` | `20.0 × 42.6 × 14.0` |
| `wrist_cam_cradle_fdm` | FDM PETG recessed PCB shroud (`2.0 mm` walls, `r = 1.5 mm` fillets) | `2.00` | PASS | `3,353.5` | `4.3` | `14.0 × 35.0 × 26.0` |
| `g11_waffle_pad_mold_fdm` | FDM PLA cavity mold (`Dragon Skin 10 NV`, `3.4 mm` pin wall) | — | PASS | `18,679.2` | `23.2` | `68.0 × 38.0 × 10.0` |

### Assembly & DFM Audit Notes
- **Assembly STEP (`tx101_g6_proto_assembly.step`, 8 solids, `231,626.1 mm³`):** `interference_free = true`, **`0` colliding pairs (`0.0 mm³` overlap)** across all 8 valid solids (4 disconnected components correspond to intentional unmodeled bearing/fastener air-gaps). Three-tier telescoping nest: turret cheeks (`±29.25 mm` inner) → `upper_arm` (`48 mm` outer) → `forearm` (`37 mm` outer) → `j4_wrist_clevis_120deg` (`48 mm` outer) → inner `j4_dorsal_bridge_cap_5052` (`41.82 mm` outer, `8.1 g`, **`+0.55 mm/side`** press-brake drift clearance, flush top at `Z = 103.8 mm`) → `wrist_cam_cradle_fdm` (`4.3 g` PETG, `3.41 mm/side` margin, coaxial vertical M3 holes at `Y = ±12.0 mm`). *Closed Sprint 62 tolerance catch:* widened `j4_bridge_fit_clear_mm` `0.15 → 0.55 mm/side` (`WC +0.067 mm min`) and moved `j2_witness_y_mm` `50.0 → 53.0 mm` (`R = 23.0 mm`, `0.947° ≤ 1.0°` WC).
- **DFM & `pending_faces` fix:** Switched all U-channel builders to implicit `extrude(...)` immediately after each `BuildSketch` (with `assert len(bp.pending_faces) == 0` regression guards). Previously, explicit `extrude(sk.sketch, ...)` left 2 pending faces behind that subsequent bare `extrude(..., mode=Mode.SUBTRACT)` calls re-extruded through the part — fixing it restored `4,364 mm³` to `upper_arm_u_channel_5052`, `2,766 mm³` to `forearm_u_channel_5052`, and `3,871 mm³` to `j4_wrist_clevis_120deg_5052`. Full **`9/9` `G6` + `3/3` `B6` = `12/12`** part audit clean (`g11_waffle_pad_mold_fdm` widened `62 → 68 mm` with M3 alignment pins moved `±27 → ±30 mm` after catching a `0.485 mm` silicone-leak wall!). All audited bent/FDM parts pass with **`findings = []`** and `0` sharp/knife edges.
- **Insertion-path & fastener audit (`gemcad_check_step`):** **`5/5` linear insertion/extraction paths PASSED (`0.0 mm³` overlap, `blocked_count = 0`)**: `turret_side_plate` L/R (`+z`), `j4_dorsal_bridge_cap_5052` (`+z` and `+x`), and `wrist_cam_cradle_fdm` (`+z`). All **`4/4` M3 driver-access cones** (`Ø6.0 mm`) clear with `blocked_by = []`. Because `2.54 mm` `5052-H32` sheet cannot supply `≥ 1.2×D` (`3.6 mm`) direct tapped engagement, **use `M3 × 10 mm` SHCS + `DIN 985` nylon-insert locknuts (through-bolted)** on all `J4` bridge-cap and cradle joints.
- **Accompanying `G7`/`G9`/`G15` software & test suite:** See [`../software/tx101_kinematics.py`](../software/tx101_kinematics.py) and [`../software/tx101_safety_sim.py`](../software/tx101_safety_sim.py) (`pytest software/` → **`19/19` PASS**), including closed-form 3-DOF planar IK (`j4_max = +120°`), `G15` active brake-chopper ODE & hot-swap droop screening, and `G9` MuJoCo `4.2.0` compliant EPDM bumper impact sweep.

---

## 3. Garage-Founder Design Features Encoded Here

1. **M3 (`3.2 mm`) hex-key witness holes at `q = 0`:** Mechanical zero-lock eliminates un-jigged midpoint drift (`$0` added cost; cuts `-24.6°` drift error from `112.9 mm` to `1.15 mm` mean across 500 FK poses in MuJoCo `4.2.0`).
2. **Tab-and-slot poka-yoke turret mortises:** Self-jigging square assembly without a granite plate or machinist vise (`0.15 mm` per-side laser-kerf allowance).
3. **Asymmetric locked jackscrew idler slot (`D3`):** Prevents crossed-belt routing (`6.47×` copper-loss penalty) and supports acoustic tensioning paired with [`../tools/belt-tuner/index.html`](../tools/belt-tuner/index.html).
4. **`F3` elbow fold relief & `F2` split side-access window:** Field belt inspection/replacement without tearing down the arm.
5. **Exact `12.0°` down-tilted front camera bracket & recessed dorsal wrist-cam cradle:** Addresses `step4_fov.py` full-pose framing and wrist-camera self-collision clearance.
6. **`$2` FDM `G11` 4-corner waffle pad mold:** Casts `Dragon Skin 10 NV` Shore 10A 4-corner pads (reduced revolute-jaw pitch-pendulum rotation `4.3×–7.9×` in MuJoCo `4.2.0` `condim=4` A/B testing; physical proof stays **OPEN GATE `G11`**).

---

## 4. Modular `B6` `18–20 V` Garage Tool-Battery UPS Dock (`tx101_b6_battery_dock.py`)

Optional plug-in auxiliary dock (status **`PRE_G15_MODULAR_DRAFT`**) — base v1 runs on `24 V` wall DC + mandatory `G15` active brake-chopper (`3.3 Ω` `HS25`); add this dock when cordless demos or brownout ride-through (`≤ 2.0 ms` ideal-diode OR-ing gap) are desired:

```sh
python cad/tx101_b6_battery_dock.py --out /tmp/tx101_b6_out
```

| Part | Alloy / Process | Gauge (mm) | Valid B-Rep | Volume (`mm³`) | Est. Mass (`g`) | BBox (`mm`) |
|---|---|---:|---|---:|---:|---|
| `b6_base_plate_6061` | `6061-T6` flat laser-cut (shared `0.187"` stock, DXF exported) | `4.75` (`0.187"`) | PASS | `68,089.2` | `183.8` | `136.0 × 108.0 × 4.75` |
| `b6_dock_riser_5052` | `5052-H32` inverted-U electronics shroud (`r_in = 2.54 mm = 1.0t`) | `2.54` (`0.100"`) | PASS | `35,400.9` | `94.9` | `104.0 × 88.0 × 30.0` |
| `b6_tool_battery_shoe_fdm` | FDM PETG brand-swappable shoe (`OPEN_G15` terminal pitch) | `2.50` | PASS | `28,491.5` | `36.2` | `90.0 × 74.0 × 12.0` |

- **Assembly (`tx101_b6_dock_assembly.step`, 3 solids, `131,981.7 mm³`):** `interference_free = true` (`0.0 mm³` overlap), `mechanically_connected = true` (`1` component), visually inspected across 2×2 + `xz` cross-section renders.
- **DFM:** `b6_dock_riser_5052` (`sheet_metal`, `spread = 0.0`) and `b6_tool_battery_shoe_fdm` (`fdm`, `unsupported_fraction = 0.0`, `0` knife edges) PASSED with `findings = []`; flat `b6_base_plate_6061` has zero bends and `r = 2.0 mm` rounded `XT60` cable-exit notch.

---

## 5. Parametric `G12`/`G9` EPDM Bulb-Trim Edge Guards (`tx101_epdm_bumpers.py`)

> **Status: `PRE_G9_CAD_SCREENING` — NOT real-validated.** Geometric compressed-chord contact area screening does **not** substitute for `≥ 1 kHz` biofidelic impact testing. Exact EPDM durometer, retention under repeated impact, and attenuation remain **OPEN GATE `G9`**.

Clip-on hollow-bulb EPDM edge guards (`10.0 mm` OD, `2.0 mm` bulb wall, `1.5 mm` U-clip wall, `0.15 mm`/side slip-fit) consume structural dimensions directly from `tx101_rc2_g6_proto.PARAMS` to cover exposed `0.100"` (`2.54 mm`) `5052-H32` flanges and `0.187"` (`4.75 mm`) `6061-T6` turret cheek top edges:

```sh
python cad/tx101_epdm_bumpers.py --out /tmp/tx101_epdm_out
```

| Part | Qty | Grip Gauge | Length (`mm`) | Valid B-Rep | Vol (`mm³`) | Est. Mass (`g` ea / total) | BBox (`mm`) |
|---|---:|---|---:|---|---:|---:|---|
| `epdm_upper_arm_top_guard` | `2` | `0.100"` | `134.0` | PASS | `9,230.7` | `10.6` / `21.2` | `134.0 × 10.0 × 15.65` |
| `epdm_forearm_top_guard` | `2` | `0.100"` | `99.0` | PASS | `6,611.6` | `7.6` / `15.2` | `99.0 × 10.0 × 15.15` |
| `epdm_j4_clevis_cheek_guard` | `2` | `0.100"` | `24.0` | PASS | `1,638.9` | `1.9` / `3.8` | `24.0 × 10.0 × 15.15` |
| `epdm_j4_distal_nose_guard` | `1` | `0.100"` | `37.6` | PASS | `2,533.7` | `2.9` / `2.9` | `37.6 × 10.0 × 15.15` |
| `epdm_turret_cheek_top_guard` | `2` | `0.187"` | `88.0` | PASS | `6,451.8` | `7.4` / `14.8` | `88.0 × 10.0 × 16.15` |

### Trim Totals, Contact-Area Screening & Verification
- **Bulk trim length (net installed, add `≥ 20%` spare cut margin):** **`551.6 mm` (`1.81 ft`)** of `0.100"` bulb-trim + **`176.0 mm` (`0.58 ft`)** of `0.187"` bulb-trim (**`58.0 g`** total installed mass at `1,150 kg/m³` typical EPDM).
- **Geometric `A_eff` screening vs. `287.60 N` / `240 N/cm²` ISO/TS 15066 chest ceiling (`PRE_G9_CAD_SCREENING`):**
  - `25%` bulb compression (`2.5 mm`, chord `8.66 mm`) over a `15 mm` patch → **`A_eff = 1.30 cm² ≥ 1.20 cm²`** (**`221.4 N/cm² ≤ 240 N/cm²`**) on all 5 guard profiles.
  - `30%` bulb compression (`3.0 mm`, chord `9.17 mm`) over a `20 mm` patch → **`A_eff = 1.83 cm² ≥ 1.20 cm²`** (**`156.9 N/cm² ≤ 240 N/cm²`**) on all 5 guard profiles.
- **Assembly (`tx101_g6_with_epdm_bumpers_assembly.step`, `17` solids, `289,908.3 mm³`, `422.15 × 129.72 × 134.71 mm`):** **`valid_solid_count = 17/17`**, **`open_shell_count = 0`**, **`interference_free = true` (`0.0 mm³` overlap across all `136/136` pairs)**. Synced to Rev 3.3f SSOT (`L1 = 140.0`, `bore_z = 93.75 mm`, symmetric `Y = ±34.00 mm` turret cheeks, `34.0 mm` outer flanges); `epdm_forearm_top_guard.step` verified `passed=true, findings=[]` with two `R = 3.6 mm` scallops keeping `F2` split-window M3 screws accessible without guard removal.
- **DFM (`gemcad_check_step`, `process="extrusion"`):** All 5 audited profiles passed with **`findings = []`**, `ray_coverage = 1.0`, `p01 = 1.48–1.50 mm`, `p50 = 2.00 mm`, and `0` sharp slivers. Visually inspected via 4-view contact sheet and `yz` cross-section render.

---

## 6. Single-Axis `G3` + `G15` Bench Test Fixture (`tx101_g3_bench_rig.py`)

> **Status: `PRE_G3_BENCH_FIXTURE_DRAFT` — Motor bolt pattern (`OPEN_G3`) and `AMT21` mounting square (`OPEN_G10`) are symbolic placeholders.** Freeze exact vendor datums before ordering final laser-cut metal.

Zero-CNC test stand sharing the exact `0.187"` (`6061-T6`) and `0.100"` (`5052-H32`) stock thicknesses as `G6` and `B6` (all flat plates nest onto one sheet). Supports closing `G3` (motor/thermal/torque), `G8` (`DRV8873HPWPR`), `G10` (`AMT21` rear-shaft absolute encoder), `G12` (`HTD-3M-324` open-front acoustic pluck run-in), and `G15` (`HS25` `3.3 Ω` brake-chopper oscilloscope proof) before cutting full 6-DOF metal:

```sh
python cad/tx101_g3_bench_rig.py --out /tmp/tx101_g3_rig_out
```

| Part | Alloy / Process | Gauge (mm) | Valid B-Rep | Vol (`mm³`) | Est. Mass (`g`) | BBox (`mm`) |
|---|---|---:|---|---:|---:|---|
| `g3_bench_base_plate_6061` | `6061-T6` flat laser-cut (DXF, `HS25` heatsink + `64×40` PCB bay) | `4.75` (`0.187"`) | PASS | `122,333.0` | `330.3` | `220.0 × 120.0 × 4.75` |
| `g3_bench_cheek_6061` | `6061-T6` flat laser-cut (DXF, `116.0 mm` belt centers, `D3` idler slot) | `4.75` (`0.187"`) | PASS | `92,777.8` | `250.5` | `196.0 × 108.75 × 4.75` |
| `g3_amt21_encoder_bracket_5052` | `5052-H32` single-bend L-bracket (`r_in = 2.54 mm = 1.0t`, `OPEN_G10`) | `2.54` (`0.100"`) | PASS | `11,311.8` | `30.3` | `48.0 × 22.0 × 80.0` |
| `g3_bench_inertia_arm_5052` | `5052-H32` flat laser-cut (`135.0 mm` lever, `3×` M5 test-mass holes) | `2.54` (`0.100"`) | PASS | `12,240.9` | `32.8` | `167.0 × 32.0 × 2.54` |

- **DXFs exported (`Unit.MM`):** `flat_6061_g3_bench_base_plate.dxf`, `flat_6061_g3_bench_cheek.dxf`, `flat_5052_g3_inertia_arm.dxf`.
- **Assembly (`tx101_g3_bench_rig_assembly.step`, `4` solids, `238,663.5 mm³`, `643.9 g` total aluminum, `220.0 × 120.0 × 215.75 mm`):** **`4/4` valid solids**, `open_shell_count = 0`, **`interference_free = true` (`0.0 mm³` overlap across all `6/6` pairs)**. Base, cheek, and `AMT21` L-bracket form `1` connected component; `g3_bench_inertia_arm_5052` sits at the intentional `9.46 mm` pulley/hub standoff clearance (`q = 0` vertical, witness hole coaxial).
- **DFM (`gemcad_check_step`):** **`4/4` PASS (`findings = []`, `ray_coverage = 1.0`)**, including `g3_amt21_encoder_bracket_5052` under `process="sheet_metal"` (`gauge_spread_ratio = 0.0`, `p50 = 2.54 mm`). Visually inspected via 4-view contact sheet and `yz` cross-section render.

---

## 7. FTO-Clean `G11-FTO` Strain-Gauge Flexure Gripper Finger (`tx101_g11_fto_strain_finger.py`)

> **Status: `PRE_G11_FTO_CAD_SCREENING` — `FTO_CLEAN_PUBLIC_DOMAIN_PRIOR_ART`.** Built on 1938 Simmons/Ruge bonded foil strain-gauge prior art paired with a **passive, unpotted** `Dragon Skin 10 NV` 4-corner waffle pad (`0` embedded barometer, `0` vacuum pump). See [`../docs/ip_legal_and_fto_screening.md`](../docs/ip_legal_and_fto_screening.md).

```sh
python cad/tx101_g11_fto_strain_finger.py --out /tmp/tx101_fto_finger_out
```

| Part | Material / Process | Gauge (mm) | Valid B-Rep | Vol (`mm³`) | Est. Mass (`g`) | BBox (`mm`) |
|---|---|---:|---|---:|---:|---|
| `g11_fto_flexure_beam_6061` | `6061-T6` flat laser-cut binocular flexure (DXF, `1.0×t` webs) | `2.54` (`0.100"`) | PASS | `4,962.2` | `13.40` | `124.0 × 22.0 × 2.54` |
| `g11_fto_pad_backing_fdm` | FDM PETG bolt-on pocket carrier (`0` overhangs, `0` knife edges) | `2.40` base | PASS | `4,486.7` | `5.70` | `54.0 × 30.0 × 4.6` |
| `g11_fto_passive_waffle_pad` | Unpotted `Dragon Skin 10 NV` (`g11_waffle_pad_mold_fdm` compatible) | `4.0+2.5` | PASS | `6,995.1` | `7.48` | `50.0 × 26.0 × 6.5` |

- **Analytical Euler-Bernoulli flexure screening (`b = h = 2.54 mm`, `L_flex = 30.0 mm`, `Z = 2.731 mm³`, `GF = 2.0`, `5 V` full bridge):**
  - `0.50 N` contact: `19.9 µε` · `0.040 mV/V` (`0.20 mV`) · `δ = 0.0024 mm` · `FoS = 201`
  - `2.00 N` rigid gate: `79.7 µε` · `0.159 mV/V` (`0.80 mV`) · `δ = 0.0094 mm` · `FoS = 50.3`
  - `11.04 N` design squeeze: `440.0 µε` · `0.880 mV/V` (`4.40 mV`) · `δ = 0.052 mm` · `FoS = 9.1`
  - `15.00 N` max grasp: `597.8 µε` · `1.196 mV/V` (`5.98 mV`) · `δ = 0.071 mm` · **`FoS = 6.70`** (vs. `276 MPa` yield)
- **DXF exported (`Unit.MM`):** `flat_6061_g11_fto_flexure_beam.dxf`.
- **Assembly (`tx101_g11_fto_finger_assembly.step`, `3` solids, `16,443.9 mm³`, `26.58 g` total/finger, `125.0 × 30.0 × 11.44 mm`):** **`passed = true` (`findings = []`)**, **`3/3` valid solids**, `open_shell_count = 0`, **`interference_free = true` (`0.0 mm³` overlap)**, **`mechanically_connected = true` (`1` component)**. Carrier sits `2.54 mm` distal to flexure slot end (`X = 68.46 → 71.0 mm`) for clean strain isolation.
- **DFM (`gemcad_check_step`):** **`3/3` PASS (`findings = []`, `ray_coverage = 1.0`)**, including `g11_fto_pad_backing_fdm` (`fdm`, `unsupported_fraction = 0.0`, `knife_edge_count = 0`). Visually inspected via 4-view contact sheet and `xz` cross-section render.

---

## 8. Single-Sheet Laser-Cut Nesting & Stock Utilization (`tx101_sheet_nesting.py`)

> **Status: `PRE_G3_NESTING_ESTIMATE` — DO NOT send DXFs for production cutting.** All binary DXF/SVG artifacts remain uncommitted and are regenerated into a temporary directory on demand.

Generates all **9 unique flat DXFs (12 instances total)** directly from `tx101_rc2_g6_proto.py`, `tx101_b6_battery_dock.py`, `tx101_g3_bench_rig.py`, `tx101_g11_fto_strain_finger.py`, `tx101_belt_tensioner_audit.py`, and `tx101_belt_access_cover.py`, parses real `ezdxf` bounds (`$INSUNITS = 4`, mm), stitches closed `LINE`/`ARC`/`CIRCLE` contours to cross-check `net_area × gauge` against OpenCASCADE 3D B-Rep volumes (`≤ 2.0%`), packs parts deterministically onto standard US garage/laser-shop blanks (`0°/90°` MaxRects `bssf` + `min_blank`, `margin = 6.35 mm` / `0.25"`, `spacing = 3.175 mm` / `0.125"`), asserts zero overlap/kerf violations, and exports self-contained SVG previews (`zk0.bot`):

```sh
python cad/tx101_sheet_nesting.py --out /tmp/tx101_nesting_out
```

### Flat Part Metrology & DXF-vs-OCCT Cross-Check (`±2.0%` Gate)

| DXF | Alloy / Gauge | Qty | BBox (`mm`) | Net Area (`mm²`) | Est. Vol (`mm³`) | OCCT Ref (`mm³`) | Diff | Mass ea (`g`) |
|---|---|---:|---|---:|---:|---:|---:|---:|
| `flat_6061_base_turret_plate.dxf` | `6061-T6` `0.187"` | `1` | `130.0 × 129.72` | `10,541.9` | `50,073.9` | `50,063.1` | `+0.02%` | `135.2` |
| `flat_6061_turret_side_plate.dxf` | `6061-T6` `0.187"` | `2` | `92.0 × 122.75` | `10,056.1` | `47,766.5` | `47,747.6` | `+0.04%` | `129.0` |
| `flat_6061_b6_base_plate.dxf` | `6061-T6` `0.187"` | `1` | `136.0 × 108.0` | `14,341.5` | `68,122.4` | `68,089.2` | `+0.05%` | `183.9` |
| `flat_6061_g3_bench_base_plate.dxf` | `6061-T6` `0.187"` | `1` | `220.0 × 120.0` | `25,756.0` | `122,341.1` | `122,333.0` | `+0.01%` | `330.3` |
| `flat_6061_g3_bench_cheek.dxf` | `6061-T6` `0.187"` | `1` | `196.0 × 108.75` | `19,535.9` | `92,795.7` | `92,777.8` | `+0.02%` | `250.5` |
| `flat_6061_tensioner_base_plate.dxf` | `6061-T6` `0.187"` | `2` | `76.0 × 38.0` | `2,613.3` | `12,413.3` | `12,403.2` | `+0.08%` | `33.5` |
| `flat_6061_g11_fto_flexure_beam.dxf` | `6061-T6` `0.100"` | `2` | `124.0 × 22.0` | `1,955.7` | `4,967.4` | `4,962.2` | `+0.11%` | `13.4` |
| `flat_5052_g3_inertia_arm.dxf` | `5052-H32` `0.100"` | `1` | `167.0 × 32.0` | `4,821.4` | `12,246.4` | `12,240.9` | `+0.04%` | `32.8` |
| `flat_5052_f2_belt_access_cover.dxf` | `5052-H32` `0.100"` | `1` | `71.4 × 21.16` | `1,469.8` | `3,733.2` | `3,731.6` | `+0.04%` | `10.0` |

### Recommended Stock Sheets (`zero_overlap_verified = true` on all layouts)

| Stock Group | Recommended Blank | Min Envelope (`mm`) | Sheet Net Util | Min-Blank Net Util | Net Mass (`g`) | Parts |
|---|---|---|---:|---:|---:|---:|
| **`0.187"` `6061-T6` (strict)** | **`12 × 24 in`** (`304.8 × 609.6 mm`) | `273.9 × 479.0` | `51.41%` | **`72.81%`** | `1,225.0` | `8` |
| `0.100"` `6061-T6` (strict) | `12 × 12 in` (`304.8 × 304.8 mm`) | `136.7 × 59.9` | `4.21%` | `47.79%` | `26.8` | `2` |
| `0.100"` `5052-H32` (strict) | `12 × 12 in` (`304.8 × 304.8 mm`) | `254.3 × 44.7` | `6.77%` | `55.35%` | `42.8` | `2` |
| *`0.100"` `6061-T6` consolidated (optional)* | `12 × 12 in` (`304.8 × 304.8 mm`) | `204.0 × 95.1` | `10.98%` | `52.61%` | `69.6`\* | `4` |

\* `g3_bench_inertia_arm_5052` is flat/unbent and may optionally move onto `0.100"` `6061-T6` (`~+0.24 g` mass delta) to drop one sheet SKU. **DO NOT downgrade `g11_fto_flexure_beam_6061` to `5052-H32`** without recalculating Euler-Bernoulli yield and fatigue margins.

### Pre-`G3` Geometry Catches — **RESOLVED (1:1 DXF/3D Parity)**
1. **`base_turret_plate_6061` clamp-slot / mortise overlap (resolved):** Moved the 4× M5 desk-clamp slots to rounded tangential `SlotOverall(12.0, 5.5)` at `r = 55.0 mm`, `70°/110°/250°/290°` (`≥ 6.94 mm` edge ligament, `≥ 6.05 mm` M5 washer/head clearance from cheeks, `HS25`, bearing bore, witness hole, and `+Y` notch; `12` distinct interior contours verified).
2. **`flat_6061_base_turret_plate.dxf` `+Y` poka-yoke notch (resolved):** Added `12.0 × 6.0 mm` notch matching 3D (`+0.58% → +0.02%` DXF-vs-OCCT volume parity).
3. **`flat_6061_turret_side_plate.dxf` bottom mounting tabs (resolved):** Added both `14.0 × 4.75 mm` tabs matching 3D (`-1.28% → +0.04%` DXF-vs-OCCT volume parity).

*(All **9/9** flat DXFs now match OpenCASCADE 3D B-Rep volumes within **`+0.01% to +0.11%`**; both `tensioner_base_plate_6061` copies slot into the existing `12 × 24 in` blank with zero extra height, and `f2_belt_access_cover_5052` slots into the existing `12 × 12 in` `0.100"` sheet with zero added sheet count.)*

---

## 9. `G6` / `D2` Locked-Jackscrew `HTD-3M-324` Tensioner & Tooth-Mesh Audit (`tx101_belt_tensioner_audit.py`)

> **Status: `PRE_G3_CAD_SCREENING` — Zero-CNC rigid locked-jackscrew concept (zero passive spring idlers per `D2`/`F2`).** Regenerate locally into `/tmp`; zero binary CAD blobs are committed to git.

```sh
python cad/tx101_belt_tensioner_audit.py --out /tmp/tx101_tensioner_out
```

### Exact `HTD-3M-324` (`36T / 24T`, `p = 3.0 mm`) Loop & Tooth-Mesh Audit

| Case | Belt Length (`mm`) | Center Dist (`mm`) | Take-Up vs `116.0 mm` | Small Pulley Mesh (`24T`) | Wrap Angle | `≥ 6T` Gate |
|---|---:|---:|---:|---:|---:|---|
| Tight loop (`116.0 mm`) | `322.283` | `116.000` | `0.000 mm` | `11.62T` | `174.3°` | **PASS** |
| Nominal `HTD-3M-324` | `324.000` | `116.860` | `+0.860 mm` | `11.63T` | `174.4°` | **PASS** |
| Run-in `+1.5 mm` | `325.500` | `117.610` | `+1.610 mm` | `11.63T` | `174.4°` | **PASS** |
| End-of-life `+3.0 mm` | `327.000` | `118.361` | `+2.361 mm` | `11.63T` | `174.5°` | **PASS** |

- **Exact `DESIGN.md §2` confirmation:** `36T / 24T` at `C = 116.0 mm` produces **`L = 322.283 mm`** (**`+1.717 mm`** nominal slack vs. `324.0 mm`), giving **`~1.94×`** the `6-tooth` HTD minimum across `0–3.0 mm` stretch.
- **Assembly (`tx101_belt_tensioner_assembly.step`, `3` solids, `19,371.7 mm³`, `52.16 g`, `76.0 × 38.0 × 26.75 mm`, `15.46 mm` M4 jackscrew chamber, `8.0 mm` stroke):** **`passed = true` (`findings = []`)**, **`3/3` valid solids**, `open_shell_count = 0`, **`interference_free = true` (`0.0 mm³` overlap)**, **`mechanically_connected = true` (`1` component)**. Visually inspected via 4-view + `xz` section + top-down renders (added `16.6 × 8.6 mm` `M8 DIN 985` idler-bolt clearance through-slot caught on visual inspection).
- **Parts & DFM (`gemcad_check_step`, `sheet_metal`):**
  - `tensioner_base_plate_6061` (`0.187"` `6061-T6`, `33.49 g`, `12,403.2 mm³`, `flat_6061_tensioner_base_plate.dxf`, `$INSUNITS=4`, `24` entities): `wall_thickness PASS` (`4.75 mm`, `ray_coverage = 1.0`), `sheet_metal_gauge PASS` (`spread = 0.0`). *Note:* checker reports `dfm_sheet_metal_bend_radius` `1.70 mm` — expected heuristic false-positive on the laser-cut `M3` `SlotOverall(11.4, 3.4)` semicircle (part is flat `6061-T6`, **zero bends**).
  - `tensioner_slider_5052` (`0.100"` `5052-H32`, `11.40 g`, `4,254.9 mm³`): **PASS (`findings = []`, `spread = 0.0`)**.
  - `tensioner_end_stop_5052` (`0.100"` `5052-H32`, `7.27 g`, `2,713.6 mm³`): **PASS (`findings = []`, `spread = 0.0033`)**.

---

## 10. `G10` / `G6` Printable `3.2 mm` M3 Witness-Pin Commissioning Gauge (`tx101_witness_pin_jig.py`)

> **Status: `PRE_G10_CAD_SCREENING` — Zero-CNC, zero-overhang FDM PETG/PLA commissioning kit (`G0-IP` clean: public-domain protractor/pin gauge prior art; zero invented SKUs/prices).** Regenerate locally into `/tmp`; zero binary CAD blobs are committed to git. **SAFETY: always remove the steel M3 witness pin before energizing 24 V motor drivers.**

```sh
python cad/tx101_witness_pin_jig.py --out /tmp/tx101_witness_out
```

### Derived Exact `G6` Witness-Pin Stations & `HomingConfig` Parity

Directly imports `PARAMS` from `cad/tx101_rc2_g6_proto.py` and `HomingConfig` from `software/tx101_homing_recovery.py` (single source of truth):

| Station | Angle | Exact Radius (`mm`) | Gauge Bore (`mm`) | Datum Source |
|---|---:|---:|---:|---|
| **`J2` turret cheek** | `0°` | `23.000` | `Ø3.25` | `turret_side_plate` (`j2_witness_y_mm=53.0 - 30.0 mm`, `0.947°` WC) |
| **Upper U-channel** | `-90°` | `26.473` | `Ø3.25` | `L1 = 116.0 mm`, `upper_flange = 32.0 mm` |
| **Forearm U-channel** | `180°` | `30.332` | `Ø3.25` | `L2 = 135.0 mm`, `fore_flange = 28.0 mm` |
| **`J1` base turret** | `+90°` | `42.000` | `Ø3.25` | `base_turret_plate` (`(42.0, 0.0)`) |

- **Central coaxial datum:** `Ø16.30 mm` slip-fit bore over `F688-2RS` (`16.0 + 0.30 mm` FDM clearance).
- **`G2` / `G10` brake-hold sag window:** `±5.0°` arc go/no-go slot at `R = 34.0 mm` (`3.4 mm` wide) with **`±1.0°`** witness-tolerance ticks flanking `0°`, matching `HomingConfig.max_outage_sag_rad` and `HomingConfig.witness_tol_rad`.
- **Integrated FDM fit coupon:** `Ø3.0 / Ø3.2 / Ø3.4 mm` horizontal-hole calibration strip along the `-X` tail handle so builders verify printer hole compensation before commissioning.

### Verified OpenCASCADE `gemcad_check_step` Results (`fdm` DFM + Assembly)

| Part / Assembly | Material / Role | BBox (`mm`) | Volume (`mm³`) | Mass (`g`) | Min Wall (`mm`) | Overhang (`mm²`) | Knife Edges | Status |
|---|---|---|---:|---:|---:|---:|---:|---|
| `g10_witness_sag_gauge_fdm` | PETG/PLA (`4.0 mm` flat) | `105.0 × 90.0 × 4.0` | `21,546.99` | `27.36` | `3.200` | `0.0` | `0` | **PASS (`findings = []`, min wedge `86.49°`)** |
| `g10_witness_pin_flag_fdm` | PETG/PLA (`5.0 mm` flat, `"REMOVE BEFORE POWER-ON"` flag) | `57.6 × 16.0 × 5.0` | `3,622.50` | `4.60` | `3.000` | `0.0` | `0` | **PASS (`findings = []`, flush `Ø16.0 mm` boss)** |
| `g10_witness_park_clip_fdm` | PETG/PLA (`4.0 mm` flat bench saddle) | `34.0 × 24.0 × 4.0` | `3,125.21` | `3.97` | `3.301` | `0.0` | `0` | **PASS (`findings = []`)** |
| `m3_witness_pin_ref` | Reference ISO 4762 `M3 × 25 mm` steel pin envelope (do NOT print for torque-loaded checks) | `5.5 × 5.5 × 28.0` | `242.15` | `1.90` | — | — | — | Contact/fit reference only |
| **`tx101_witness_pin_jig_assembly.step`** | Gauge + seated flag + M3 pin @ `J2` `q = 0` | `122.74 × 90.0 × 28.0` | **`25,411.64`** | — | — | — | — | **PASS (`3/3` valid, `0.0 mm³` overlap, `1` component)** |

- **Total printable kit mass:** **`35.93 g` PETG** (flat `z = 0` bed contact, zero supports required).
- **Visual inspection polish (v2 6-panel + `XZ` section renders):** Enlarged flag boss `14.0 → 16.0 mm` to sit flush with the paddle width, and rotated assembled safety flag `35° → -50°` into the open lower-right quadrant so the `±5.0°` sag arc slot and `±1.0°` ticks stay 100% unobstructed; `XZ` cross-section confirms dead-flush `M3` SHCS head seating at `z = 7.0 mm` with clean shank slip clearance.

---

## 11. `F2` / `G12` Split Side-Access Belt-Service Cover & Dust Gasket (`tx101_belt_access_cover.py`)

> **Status: `PRE_G6_CAD_SCREENING` — Zero-CNC removable belt-inspection & replacement cover + dust gasket (`G0-IP` clean; zero invented SKUs/prices).** Regenerate locally into `/tmp`; zero binary CAD blobs are committed to git. Do NOT send DXFs for production cutting until `G2`/`G3`/`G6`/`G12` freeze final forearm & Viton V-ring seal datums.

```sh
python cad/tx101_belt_access_cover.py --out /tmp/tx101_belt_cover_out
```

### Derived Exact `G6` Mating Dimensions (`forearm_u_channel_5052`, `-Y` Wall)

- **Belt-access window:** `56.70 × 11.76 mm` (`R = 2.5 mm`), centered at `X = 67.50 mm`, `Z = 15.68 mm` (`Y = -18.50 mm` outer wall).
- **`4× M3` screw pattern:** `64.80 × 14.56 mm` pitch (`X = 35.10 / 99.90 mm`, `Z = 8.40 / 22.96 mm`, `Ø3.40 mm` clearance holes).
- **Cover & gasket outer envelope:** **`71.40 × 21.16 mm`** (`R = 2.5 mm`, symmetric `3.30 mm` margin on all 4 sides around M3 centers; `Z = [5.10, 26.26 mm]` clears the lower `r_out = 5.08 mm` bend tangent and stays `1.74 mm` below the top flange edge).
- **Clamp-stack fastener catch:** `2.54 mm` (wall) + `1.60 mm` (TPU gasket) + `2.54 mm` (cover) = **`6.68 mm` clamped stack** → mandates **`4× ISO 4762 M3 × 12 mm` SHCS + `DIN 985` nyloc nuts** (`M3 × 10 mm` leaves only `3.32 mm < 4.0 mm` nut height).

### Verified OpenCASCADE `gemcad_check_step`, DXF Parity & Visual Inspection

| Part / Assembly | Material / Process | Dimensions (`mm`) | Volume (`mm³`) | Mass (`g`) | Verified Result |
|---|---|---|---:|---:|---|
| `f2_belt_access_cover_5052` | `0.100"` `5052-H32` flat laser-cut | `71.40 × 21.16 × 2.54` | `3,731.62` | `10.00` | **`sheet_metal` DFM PASS (`findings = []`, `spread = 0.0`, min wall `1.610 mm`)** |
| `f2_belt_dust_gasket_fdm` | `1.60 mm` TPU 95A FDM (or cut EPDM/neoprene) | `71.40 × 21.16 × 1.60` | `1,181.21` | `1.43` | **`fdm` DFM PASS (`findings = []`, `0.0 mm²` overhang, `0` knife edges)** |
| `forearm_u_channel_ref` | `0.100"` `5052-H32` (`tx101_rc2_g6_proto.py`) | `171.0 × 37.0 × 28.0` | `31,624.70` | `84.75` | Reference mating channel |
| **`tx101_belt_access_cover_assembly.step`** | Forearm + gasket + cover seated on `-Y` | `171.0 × 41.14 × 28.0` | **`36,537.53`** | — | **PASS (`3/3` valid, `0.0 mm³` overlap, `1` component)** |

- **Added mass on forearm:** **`+11.43 g`** (`10.00 g` cover + `1.43 g` gasket).
- **DXF-vs-OCCT parity (`flat_5052_f2_belt_access_cover.dxf`):** `$INSUNITS = 4` (mm), `12` entities, `4` interior hole rings, `1,469.339 mm²` net area → **`3,732.12 mm³` vs `3,731.62 mm³` OCCT (`+0.0134%`)**.
- **Real CAD defect caught on v1 visual inspection (resolved):** At the initial `76.0 mm` width, the cover left edge (`X = 29.50 mm`) overlapped the forearm `Ø3.2 mm` `q = 0` witness hole (`X = 29.70 mm`, rim `31.30 mm`, `Z = 9.52 mm`), blocking commissioning pin insertion. Narrowing symmetrically to **`71.40 mm`** moved the left edge to **`X = 31.80 mm`** (**`+0.50 mm` clear gap** to the witness-hole rim); confirmed visually on v2 `XZ` overlay and `YZ` alignment/window sections.

---

## 12. Anti-Trap Base Deflector Skirt & Wrist-Cam FOV Audit (`tx101_base_deflector_skirt.py`)

> **Status:** `PRE_G6_CAD_SCREENING` — Real-bench-motivated zero-CNC FDM PETG/PLA accessory (zero overhangs, zero invented SKUs or prices). Stationary base mass adds **`0.0 g`** to moving arm links (`J2–J6`).

Wraps the **`Ø130.0 mm`** `base_turret_plate_6061` with a smooth **`35.06°`** sloped collar (`r_in = 65.25 mm`, `r_crest = 67.50 mm`, `r_out = 96.00 mm`, `h = 22.00 mm`, blunt `2.00 mm` toe) so small tabletop objects deflect radially outward instead of wedging in the inner base-flange notch (`r ≈ 8–10 cm`). Two halves lock along `X = 0` via full-height flush tongue-and-groove joints (`0.25 mm` clearance, zero downward overhang).

```sh
python cad/tx101_base_deflector_skirt.py --out /tmp/tx101_skirt_out
```

| Part | Volume (`mm³`) | Solid PETG Mass (`g`) | `bbox` (`mm`) | `fdm` DFM (`gemcad_check_step`) |
|---|---:|---:|---|---|
| `base_deflector_front_fdm` (`+X` smooth) | `93,841.06` | `119.18` | `100.0 × 192.0 × 22.0` | **`PASS`** (`findings=[]`, `0.0 mm²` overhang, `0` knife edges, min wedge `52.62°`, `p01=2.211 mm`) |
| `base_deflector_rear_fdm` (`-X` `45°` gable `20×17 mm`) | `87,990.85` | `111.75` | `99.48 × 192.0 × 22.0` | **`PASS`** (`findings=[]`, `0.0 mm²` overhang, `0` knife edges, min wedge `49.34°`, `min=1.358 mm`) |
| **`tx101_base_deflector_assembly.step`** (`5` solids) | `325,781.1` | `231.61` *(skirt only, solid)* | `191.48 × 192.0 × 122.75` | **`5/5` valid, `0.0 mm³` overlap** (`10/10` pairs; `2` components = symmetric `Y = ±34.00 mm` base/cheeks + `0.25 mm` slip-fit skirt) |

*Real-world print weight at `15%` gyroid infill is substantially lower than the `100%` solid B-Rep estimate above; tune `fit_clear_mm` to your printer.*

### `wrist_cam_cradle_fdm` FOV & `J4 +120°` Clearance Audit (`70° × 50°` Nominal USB UVC Placeholder)

- **Half-diagonal FOV:** `40.07°` vs. `Ø15.0 mm` baffle max half-angle **`61.93°`** (**`+21.85°` clear margin, `bezel_clip_detected = false`**).

| `J4` Pitch | Lens `(X, Z)` (`mm`) | Tabletop Axis Hit `X` (`mm`) | Clearance to Skirt Rim (`mm`) |
|---|---:|---:|---:|
| `0°` | `(300.0, 117.8)` | *(horizontal)* | `225.4` |
| `+45°` | `(308.4, 85.3)` | `393.7` | `221.6` |
| `+95°` | `(288.2, 54.3)` | `283.4` | `194.9` |
| **`+120°`** | `(270.3, 48.0)` | **`242.6`** | **`176.2`** |

- **v1 defects caught & fixed before push:** (1) `BuildPart` implicit origin addition produced `500.97 mm³` floating socket boxes (fixed via pure solid algebra outside `BuildPart` + `full & tongue_raw` full-height flush lap), (2) rear slot `Rot()` sliced a wide `Y` band (fixed via `Plane.YZ` extrude along `+X` with self-supporting `45°` gable `20 × 17 mm` arch leaving a `5.0 mm` crest bridge).

---

## 13. ADR-08 Optional Drop-In 2.5D CNC Endurance Bearing Hubs (`tx101_cnc_bearing_hubs.py`)

> **Status: `PRE_G6_CAD_SCREENING_ADR08_OPTIONAL_2P5D_CNC` — Optional endurance upgrade (`v1-Pro-Hubs`) over the 100% zero-CNC default (`v1-Core`).** Zero invented SKUs/prices; export to `/tmp` only (zero binary CAD blobs committed to git).

All `9` primary frame plates remain 100% zero-CNC (`v1-Core`). These **2 single-setup flat `6061-T6` 2.5D CNC hubs** share exact datums with `tx101_rc2_g6_proto.py` and are promoted to mandatory for multi-week continuous duty **only** if `G3`/`G6` bench testing shows raw laser bores + retaining compound exceed **`0.10 mm` radial runout** or cause `48 h` belt-tension ripple.

```sh
python cad/tx101_cnc_bearing_hubs.py --out /tmp/tx101_cnc_hubs_out
```

| Part / Assembly | Material / Tolerance | BBox (`mm`) | Volume (`mm³`) | Mass (`g`) | Verified Result (`gemcad_check_step`) |
|---|---|---|---:|---:|---|
| `j1_hollow_turret_hub_cnc` | `12.0 mm` `6061-T6`; `Ø52.00 (+0.030/-0.000)` ISO H7 `6808-2RS` pocket + `Ø44.00` hollow-shaft bore + `6× M4` (`PCD 68.0`) | `82.0 × 81.21 × 12.0` | `38,280.63` | `103.36` | **`PASS`** (`valid=True`, `findings=[]`, `p01=3.624 mm` wall) |
| `j2j3_coaxial_bearing_hub_cnc` | `10.0 mm` `6061-T6`; `Ø16.00 (+0.018/-0.000)` ISO H7 `F688-2RS` pocket + `Ø12.00` bore + `3× M3` (`R=20.0`) + `R=23.0` witness ear | `46.14 × 48.39 × 10.0` | `9,401.01` | `25.38` | **`PASS`** (`valid=True`, `findings=[]`, `min=2.886 mm` wall) |
| **`tx101_cnc_bearing_hubs_assembly.step`** (`4` solids) | `base_turret_plate` + `j1_hub` + `turret_side_plate` + `j2_hub` | `130.0 × 129.72 × 134.75` | **`144,418.2`** | — | **`PASS`** (**`4/4` valid, `0.0 mm³` overlap, `6/6` pairs, `1` component**, symmetric `+38.75 mm` outer cheek face) |

- **Analytical mating clearances (all positive):** `J1` hub vs. desk-clamp slots **`11.25 mm`**, vs. `HS25` holes **`4.27 mm`**, `M4` cbore wall to `Ø52` H7 **`4.25 mm`**; `J2/J3` core vs. `D3` idler slot **`2.28 mm`**, witness wall to `Ø16` H7 **`13.40 mm`**, `0°` ear to cheek right edge **`6.00 mm`**, `+Y` witness ear to cheek top **`0.75 mm`**.
- **Visual inspection:** 3-panel `XZ` / `XY` / `YZ` cross-section render verified clean bearing seating shoulders (`4.0 mm` radial outer-race lip on `J1`, `2.0 mm` on `J2/J3`), unobstructed `Ø44.0 mm` hollow-shaft cable bore, and dead-on `R = 23.0 mm` `q2 = 0` witness-pin alignment.
- **TPU Pivot Dust Boots (`tx101_pivot_dust_boots.py`, post-`F-04` sync):** `J2_GAP_MM = 10.00 mm` (symmetric `Y = ±34.00 mm` cheeks; `j2_pivot_dust_boot_tpu` `4.60 mm` centered with `2.70 mm`/side clearance), **`tx101_pivot_dust_boots_assembly.step`** **`6/6` valid, `0.0 mm³` overlap** (`15/15` pairs, `126,406.2 mm³`, `373.0 × 62.75 × 122.75 mm`) at `q3 = 0°` with J4 shield aligned on the real J4 bore `(309.0, y, 93.75)`. *Note:* upward elbow hyper-extension beyond `~-14°` requires chamfering the square `-18 mm` proximal forearm bottom lip.
