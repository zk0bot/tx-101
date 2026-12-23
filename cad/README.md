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
| `upper_arm_u_channel_5052` | `5052-H32` press-brake bent (`r_in = 2.54 mm = 1.0t`) | `2.54` (`0.100"`) | PASS | `32,283.6` | `86.5` | `152.0 × 48.0 × 32.0` |
| `forearm_u_channel_5052` | `5052-H32` press-brake bent (`r_in = 2.54 mm = 1.0t`) | `2.54` (`0.100"`) | PASS | `28,858.3` | `77.3` | `171.0 × 37.0 × 28.0` |
| `front_cam_bracket_12deg_5052` | `5052-H32` bent (`12.0°` down-tilt) | `2.54` (`0.100"`) | PASS | `8,180.4` | `21.9` | `42.0 × 36.0 × 57.6` |
| `j4_wrist_clevis_120deg_5052` | `5052-H32` bent (`+120°` inward pitch relief) | `2.54` (`0.100"`) | PASS | `7,591.1` | `20.3` | `52.0 × 48.0 × 28.0` |
| `wrist_cam_cradle_5052` | `5052-H32` dorsal recessed bay | `2.54` (`0.100"`) | PASS | `5,759.0` | `15.4` | `14.5 × 37.1 × 28.0` |
| `g11_waffle_pad_mold_fdm` | FDM PLA cavity mold (`Dragon Skin 10 NV`) | — | PASS | `16,399.2` | `20.3` | `62.0 × 38.0 × 10.0` |

### Assembly & DFM Audit Notes
- **Assembly STEP (`tx101_g6_proto_assembly.step`, 7 solids, 14,928 tris):** `interference_free = true`, **`0` colliding pairs (`0.0 mm³` overlap)**, `is_watertight = true`, `is_manifold = true`. Three-tier telescoping nest: turret cheeks (`±29.25 mm` inner) → `upper_arm` (`48 mm` outer) → `forearm` (`37 mm` outer) → `j4_wrist_clevis_120deg` (`48 mm` outer). Dorsal bridge plate connecting the `wrist_cam_cradle` bolts to the open top of the `J4` clevis is queued for the post-`G3` pass.
- **Sheet-metal DFM:** Both U-channels pass wall-thickness & uniform-gauge checks (`median = 2.54 mm`, `gauge_spread_ratio ≤ 0.004`) with real `r_in = 2.54 mm` (`1.0t`) / `r_out = 5.08 mm` (`2.0t`) longitudinal bends and `2.5 mm` rounded fillets on the `F3` fold-relief notch and `F2` split side-access window (sharp-edge count reduced from `7 → 1` on forearm, `3 → 1` on upper arm — the single remaining edge is the flat distal cut boundary where the `F3` notch meets the end face, not a brake bend).
- **Accompanying `G7`/`G9`/`G15` software & test suite:** See [`../software/tx101_kinematics.py`](../software/tx101_kinematics.py) and [`../software/tx101_safety_sim.py`](../software/tx101_safety_sim.py) (`pytest software/` → **`19/19` PASS**), including closed-form 3-DOF planar IK (`j4_max = +120°`), `G15` active brake-chopper ODE & hot-swap droop screening, and `G9` MuJoCo `4.2.0` compliant EPDM bumper impact sweep.

---

## 3. Garage-Founder Design Features Encoded Here

1. **M3 (`3.2 mm`) hex-key witness holes at `q = 0`:** Mechanical zero-lock eliminates un-jigged midpoint drift (`$0` added cost; cuts `-24.6°` drift error from `112.9 mm` to `1.15 mm` mean across 500 FK poses in MuJoCo `4.2.0`).
2. **Tab-and-slot poka-yoke turret mortises:** Self-jigging square assembly without a granite plate or machinist vise (`0.15 mm` per-side laser-kerf allowance).
3. **Asymmetric locked jackscrew idler slot (`D3`):** Prevents crossed-belt routing (`6.47×` copper-loss penalty) and supports acoustic tensioning paired with [`../tools/belt-tuner/index.html`](../tools/belt-tuner/index.html).
4. **`F3` elbow fold relief & `F2` split side-access window:** Field belt inspection/replacement without tearing down the arm.
5. **Exact `12.0°` down-tilted front camera bracket & recessed dorsal wrist-cam cradle:** Addresses `step4_fov.py` full-pose framing and wrist-camera self-collision clearance.
6. **`$2` FDM `G11` 4-corner waffle pad mold:** Casts `Dragon Skin 10 NV` Shore 10A 4-corner pads (reduced revolute-jaw pitch-pendulum rotation `4.3×–7.9×` in MuJoCo `4.2.0` `condim=4` A/B testing; physical proof stays **OPEN GATE `G11`**).
