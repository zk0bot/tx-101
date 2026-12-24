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
| `base_turret_plate_6061` | `6061-T6` flat laser-cut (no bends, `HS25` dump-resistor holes) | `4.75` (`0.187"`) | PASS | `50,099.0` | `135.3` | `130.0 × 129.7 × 4.75` |
| `turret_side_plate_6061` (×2) | `6061-T6` flat laser-cut (no bends) | `4.75` (`0.187"`) | PASS | `47,747.6` | `128.9` ea | `92.0 × 122.8 × 4.75` |
| `upper_arm_u_channel_5052` | `5052-H32` press-brake bent (`r_in = 2.54 mm = 1.0t`) | `2.54` (`0.100"`) | PASS | `36,647.3` | `98.2` | `152.0 × 48.0 × 32.0` |
| `forearm_u_channel_5052` | `5052-H32` press-brake bent (`r_in = 2.54 mm = 1.0t`) | `2.54` (`0.100"`) | PASS | `31,624.7` | `84.8` | `171.0 × 37.0 × 28.0` |
| `front_cam_bracket_12deg_5052` | `5052-H32` bent (`12.0°` down-tilt) | `2.54` (`0.100"`) | PASS | `8,180.4` | `21.9` | `42.0 × 36.0 × 57.6` |
| `j4_wrist_clevis_120deg_5052` | `5052-H32` bent (`+120°` inward pitch relief, M3 cap holes) | `2.54` (`0.100"`) | PASS | `11,411.9` | `30.6` | `52.0 × 48.0 × 28.0` |
| `j4_dorsal_bridge_cap_5052` | `5052-H32` bent (inner inverted-U bridge, `0.15 mm`/side slip-fit) | `2.54` (`0.100"`) | PASS | `3,071.0` | `8.2` | `20.0 × 42.6 × 14.0` |
| `wrist_cam_cradle_fdm` | FDM PETG recessed PCB shroud (`2.0 mm` walls, `r = 1.5 mm` fillets) | `2.00` | PASS | `3,353.5` | `4.3` | `14.0 × 35.0 × 26.0` |
| `g11_waffle_pad_mold_fdm` | FDM PLA cavity mold (`Dragon Skin 10 NV`, `3.4 mm` pin wall) | — | PASS | `18,679.2` | `23.2` | `68.0 × 38.0 × 10.0` |

### Assembly & DFM Audit Notes
- **Assembly STEP (`tx101_g6_proto_assembly.step`, 8 solids, `231,702.6 mm³`):** `interference_free = true`, **`0` colliding pairs (`0.0 mm³` overlap)** across all 8 valid solids (4 disconnected components correspond to intentional unmodeled bearing/fastener air-gaps). Three-tier telescoping nest: turret cheeks (`±29.25 mm` inner) → `upper_arm` (`48 mm` outer) → `forearm` (`37 mm` outer) → `j4_wrist_clevis_120deg` (`48 mm` outer) → inner `j4_dorsal_bridge_cap_5052` (`42.62 mm` outer, flush top at `Z = 103.8 mm`) → `wrist_cam_cradle_fdm` (`4.3 g` PETG, coaxial vertical M3 holes at `Y = ±12.0 mm`; minor `~1.27 mm` edge overhang past top bend tangent).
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
