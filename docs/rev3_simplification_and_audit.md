# TX-101 Rev 3 — Zero-Compromise Simplification & Blind 4-Expert Audit Closure

> **Status:** `SIM_SCREENING_ONLY` — Physical bench gates **`G2`–`G15` remain `OPEN`**. Initial blind 4-expert panel verdict on **Rev 3.0** was **`REJECT`** (4 P0 + 5 P1 + 2 P2 defects caught!). All mechanical/software/doc P0s and key P1s were **immediately fixed in Rev 3.1/3.2** below; physical `G13`/`G6`/`G9`/`G15` bench gates remain mandatory before cutting metal.

## 1. Blind 4-Expert Audit Findings & Closure Log

| Sev | Seat | Defect Caught in Rev 3.0 | Fix Applied in Rev 3.1 / 3.2 | Verification |
|---|---|---|---|---|
| **P0** | S1 Sheet-Metal/DFM | `J6-LS` angled push-link dead-pointed at `gap = 36.6 mm`, hit `84°` pressure angle at `5 mm`, nut bottomed out at `30 mm`, carriage clashed bridge | Replaced push-links with **direct opposed `LH/RH Tr8×8` transverse lead screw** + 90° brass miter gear pair + full-length `Y=±56 mm` `Ø5 mm` chrome guide rods + **`LM5UU` linear bushings** (zero toggle jam, `0.0°` wedge, full `0.6..85 mm` travel!) | Visually verified in `tx101_rev3_closeups_pbr.png` (`CUT 2`) + live `CAD Viewport` |
| **P0** | S1 Sheet-Metal/DFM | Turret U-yoke web (`Ø128 mm`) protruded `23.25 mm` outboard of bend lines (`r_in=0.0`, no corner reliefs, `0.2 mm` Z step) | Trimmed bottom web strictly to bend lines **`Y=±40.75 mm`**, added `4×` corner bend relief notches, modeled **`1T = 3.18 mm`** inside bend-root fillets, flush `Z=54.0 mm` datum | Visually verified in `CUT 1` closeup |
| **P0** | S1 Sheet-Metal/DFM | Base cowling unprintable (inverted cup), `bulk_cap` clashed ceiling (`-0.30 mm`), `M1` hit front wall, rear wall hit `(-154,0)` bolt slot, stagnant `HS25` heat, `XT30`-sized hole for `XT60` | Split flat-bottomed `35°` skirt + **support-free flat-top-down `PETG` electronics cowl**: ceiling raised **`+7.3 mm`**, front wall aft of `X=-74`, rear wall cleared at `X=-146`, **side intake + top chimney louvers**, true `XT60` (`16×16×8.2` + `22×14` access), and **rotated `DRV8873` PCB `90°`** (`52×72 mm`) so it sits 100% inside the cowl with zero overhang | Visually verified in `CUT 5` closeup |
| **P0** | S2 Controls/Safety | `MuJoCoTX101Transport.read_state()` summed `qfrc_applied + qfrc_constraint`, causing spurious `backdrive_detected` trips from dry `frictionloss` & normal table contacts; also stayed active during `stall_fault` | Removed `qfrc_constraint` from external disturbance proxy (`qfrc_applied` only) and gated `backdrive_detected` off when `stall_fault` zeros torque | `test_tx101_lerobot_adapter.py` (`10/10` pass) |
| **P1** | S1 Sheet-Metal/DFM | Snap-in `TPU` `F2` plug had `0.10 mm` loose clearance, zero barbs, and 4 legacy M3 holes drilled under flange | Removed legacy M3 holes (`split_access=False`), added **`+0.3 mm` barbed crush ribs** and molded pull tab | Visually verified in `CUT 3` closeup |
| **P1** | S3 Dataset/Report | `so101_dropin_sim_report.md` placed weld-assisted `cable_clip` alongside zero-weld parity rows and mixed `36T` (`10°`) vs `48T` (`7.5°`)/`24T` (`15°`) tooth-skip ratios | Separated `cable_clip` (`weld_mode=True`) cleanly from zero-weld certified metrics and documented exact `60T`/`72T`/`48T`/`24T` tooth-pitch angles | Updated `docs/so101_dropin_sim_report.md` |
| **P1** | S2 Live-Bench Tests | `test_tx101_live_bench_parity.py` defined `LIVE_SURFACE_Z=-0.015` without using it | Wired `LIVE_SURFACE_Z` directly into table and `paper_ball` geometry in `test_ep18_broom_sweep_tight_self_rescue_in_mujoco` | `test_tx101_live_bench_parity.py` (`5/5` pass) |
| **P2** | S3 Staleness Stats | `summarize_camera_staleness_percentiles` skipped `len(seqs)==len(vals)`, extra-camera validation, and non-adjacent duplicate detection | Added length/camera key parity assertions, seen-set duplicate detection, and `loop_hz`-derived threshold parameterization | Verified in `test_tx101_live_bench_parity.py` |
| **P2** | S4 `G0-IP`/Supply | `ip_legal_and_fto_screening.md` omitted Rev 3 `J6-LS`, `TPU` plug, generic EU/US `K-factor`, and sole-source IC alternates | Added all 3 rows + dual-source alternates (`AS5048A`/`MT6701`, `DRV8874`/`TB67H450`, `27 mm` piezo disc) | Updated `docs/ip_legal_and_fto_screening.md` |

## 2. Open Follow-Up Items Before Metal Cut (`G6` / `G13` / `G15`)
- **Single-source CAD/MJCF/Kinematics sync:** **Closed for Rev 3.3f** via [`cad/tx101_rev33f_ssot.json`](../cad/tx101_rev33f_ssot.json) + `software/test_tx101_ssot_parity.py` (checks `L1/L2/L_WRIST/Z_pad`, `354-3M-6` belt, `10.7 N/jaw` pinch, `μ=1.2`, `condim=3`, tooth-pitch ratios, and docs to `< 0.5 mm`). Legacy `tx101_kinematics.py:31` retains RC2 `36T` (`10.0°`/tooth) pending `G13`.
- **Complete fastener manifest for Rev 3.3f:** **Closed** — modeled the remaining `8×` `DIN 472` `LM5UU` retaining snap rings, `4×` `M3` cowl corner SHCS screws (flush on top perimeter wall `Z = 36.85 mm`), and `4×` `M3` bevel/miter-gear set screws directly in `tx101_rev3_assembly.py` (which now reads `L1/L2/L_WRIST` straight from `cad/tx101_rev33f_ssot.json`!). Verified **`221` valid CAD solids (`56` explicit fastener/retaining solids, `9.48 MB`, `z_min_mm = 0.0`, `wrist_asym_mm = 0.0`)**, visually inspected in Blender 4.2 Cycles OptiX close-ups and refreshed in live `CAD Viewport` (`scene_cce1f0cb8abd4725`, `271` nodes).
- **`Tr8×8` vs `Tr8×2` bench test (`G13`):** Weigh real `J6-LS` carriage mass (likely `>165 g` with steel rods & brass miters), measure `F_axial` efficiency under dust, and decide whether `Tr8×2` (`0 W` hold, `+0.225 h` B6 runtime) beats backdrivable `Tr8×8` for manual pinch-release safety.
- **Thermal test (`G15`):** Measure `HS25` dump-resistor surface temp and `PETG` (`Tg≈75 °C`) cowl ceiling temp during worst-case repeated stops (upgrade cowl to `ASA`/`ABS` or aluminum top shield if `> 60 °C`).

## 3. Rev 3.3f Reach-Balanced CAD Sync (`L1 = 140.0`, `L2 = 155.0`, `L_WRIST = 63.7`, `Z_pad = -60.0 mm`)
- **Zero `J5` motor redesign:** Kept Rev 3.2 `L_WRIST = 63.7 mm` verbatim (`j5_roll_gearhead_fwd` and `j5_output_shaft` fit cleanly with zero overhang) and lengthened only the sheet-metal U-channels (`L1: 116 → 140 mm`, `L2: 135 → 155 mm`, folded `J4` bulkhead tab shifted to `X = L2 - 37.0 = 118.0 mm`, `j4_inline_centered` at `X = 116.6 mm`, `j4_bevel_pinion_18t` at `X = 138.0 mm`).
- **Off-the-shelf belt:** `2 × 140 + 72 = 352.0 mm` pitch → standard **`354-3M-6` (118T)** HTD-3M upper belt (`+1.0 mm`/span idler take-up).
- **Shortened parallel blade (`Z_pad = -60.0 mm`):** `67.0 mm` `6061-T6` parallel blades with full `G11-FTO` tactile stack shifted `X: 60 → 40 mm` (`strain_gauge`: `24 → 18 mm`).
- **Torque safety margin (`500 g` payload, `μ = 1.2` preserved):** static full-horizontal `J2 = 3.65 N·m` (`FoS = 4.66×` vs `17.0 N·m`), `J3 = 2.14 N·m` (`FoS = 7.93×`); dynamic MuJoCo `4.2.0` crate lift (`z: 0.025 → 0.0725 m`): `J2_peak = 2.53 N·m` (`FoS = 6.72×`), `J3_peak = 1.63 N·m` (`FoS = 10.45×`).
- **CAD & Render Verification (initial Rev 3.3f pass, superseded by `221`-solid manifest in §2):** `tx101_rev3_assembly.py` initially rebuilt **`205` valid solids** (`9.12 MB`, `40` fastener solids, `14` nodes, `z_min_mm = 0.0`, `wrist_asym_mm = 0.0`, `wrist_y_span = [-58.25, +58.25] mm`), later expanded to **`221` valid solids (`56` fasteners)** with the `8× DIN 472` snap rings, `4× M3` cowl corner SHCS, and `4× M3` bevel/miter set screws listed in §2.
- **Full `35/35` Zero-Weld Drop-In Result:** **`22 / 35` (`62.9%`)** vanilla (`eye_drops_to_basket 15/15 = 100.0%` in `15.5–35.0 s`, `block_stack 7/13`, `tool_insert 0/7`, `0` timeouts), rising to **`26 / 35` (`74.3%`)** with `radial_min_tilt_candidates()` (`block_stack 10/13`) + pan-at-height carry (`tool_insert 1/7`). Combined with separated weld-assisted `cable_clip` (`20/20`, `weld_mode=True`): **`46 / 55` (`83.6%`)**. See [`so101_dropin_sim_report.md`](so101_dropin_sim_report.md).

## 4. Physical Bench Test Cards (Mandatory Before Cutting Metal / Closing `G13` & `G15`)

> **Note:** Both gates remain **`OPEN`** (`SIM_SCREENING_ONLY`). Thresholds below are concrete pass/fail criteria for the solo garage builder using commodity tools (kitchen scale, lug/luggage spring scale, multimeter, IR thermometer or K-type thermocouple).

### Card `G13` — `J6-LS` Carriage Mass, `Tr8×8` vs `Tr8×2` Efficiency & Manual Release Safety
- **Tools:** `0.1 g` kitchen scale, `0–50 N` luggage/spring scale, `24 V` bench PSU w/ current readout, dry flour/cornstarch dust cup (optional dirty test).
- **Procedure:**
  1. Weigh assembled `J6-LS` head (`housing + Tr8×8 screw + rods + LM5UU + POM nuts + blades + tactile stack`).
  2. Measure `0 → 80 mm` full-stroke breakaway & running current (clean, then lightly dusted); repeat `20` pinch cycles onto a `30 mm` rigid block targeting `10.7 N/jaw` (`±10%`).
  3. **Power-off release test:** Cut `24 V` while gripping a soft foam ball / egg proxy; attempt to slide both jaws open by hand.
  4. **Decision Matrix (`Tr8×8` vs `Tr8×2`):**
     - **Keep `Tr8×8` (backdrivable, preferred for human safety):** Pass if hand release succeeds effortlessly at `0 W` (`< 15 N`), total head mass `≤ 220 g`, clean/dusty axial force meets `≥ 10.7 N/jaw` without stalling, and `0` binding across `0.6–84.6 mm`.
     - **Switch to `Tr8×2` (`0 W` static hold):** Only if `J6` continuous-hold current exceeds thermal/battery budget (`G15` / `B6`) *and* an alternate quick-release or soft-boot emergency override is verified.

### Card `G15` — `HS25` Dump-Resistor & Cross-Flow `PETG` Rear Cowl Thermal Soak
- **Tools:** IR thermometer or taped K-type thermocouple, `24 V` PSU, stopwatch, stock `PETG` cowl (4× `M3` corner SHCS installed).
- **Procedure:**
  1. Tape thermocouple to **cowl interior ceiling directly over `HS25`** and **exterior rear cowl surface**.
  2. Log ambient `T_amb`. Run `30 min` continuous worst-case cycle (repeated `J2/J3` stop-start regen dumps every `2 s`, `500 g` payload).
  3. Record peak `T_HS25`, `T_cowl_ceiling`, `T_DRV8873`, and `T_bulk_cap`. Inspect cowl for sag, creep, or louver warp after cool-down.
- **Pass / Fail Criteria:**
  - **PASS (`PETG` cowl OK):** `T_cowl_ceiling ≤ 60 °C` (`≥ 15 °C` margin below `PETG` `Tg ≈ 75 °C`), `T_DRV8873 ≤ 85 °C`, `T_HS25 ≤ 120 °C`, zero visible warp.
  - **FAIL (`> 60 °C` ceiling):** Reprint cowl in **`ASA`/`ABS`** (`Tg ≈ 95–105 °C`) or add a `1 mm` `5052` aluminum radiant baffle plate above `HS25` before re-running `G15`.

## 5. Warren-Truss Sheet-Metal Lightening & "Warm Precision" Finish (`PO-2` Closed)

> **Design intent:** AR-handguard-inspired alternating filleted isosceles **Warren-truss cutouts** along the neutral axis cut moving aluminum mass at **`$0` extra SendCutSend laser-cut cost** while preserving `2.54 mm` (`0.100"`) `5052-H32` flanges, zero oil-canning, and cohesive desk-friendly studio aesthetics.

### Measured OpenCASCADE Mass Deltas (Real B-Rep Volumes)
| Part | Baseline Slotted (`g`) | Warren-Truss (`g`) | Mass Delta | `gemcad_check_step` (`sheet_metal`) |
|---|---:|---:|---:|---|
| `upper_arm_u_channel_5052` *(Rev 3.3f `L1=140`, `34 mm` outer flange for `+0.82 mm` Z clear)* | `98.2` *(pre-truss)* | **`113.4`** *(full 3D B-Rep w/ `34 mm` flange & Warren truss)* | *Synced to `tx101_mass_rollup.py`* | **`PASS` (`findings: []`, `spread=0.0`, `gauge=2.54 mm`)** |
| `forearm_u_channel_5052` *(Rev 3.3f `L2=155`, `28 mm` flange)* | `84.8` *(pre-truss)* | **`92.3`** *(full 3D B-Rep w/ Warren truss)* | *Synced to `tx101_mass_rollup.py`* | **`PASS` (`findings: []`, `spread=0.0038`, `R=2.1 mm`)** |
| `turret_side_plate_6061` *(×2 flat, `2-bay` truss)* | `128.9` ea | **`126.0` ea** | **`-5.8 g` pair (`-2.2%`)** | Flat `6061-T6` laser-only (zero bends; `0.04%` DXF↔OCCT) |
| `j4_wrist_clevis_120deg_5052` *(`34 mm` outer flange for `+0.82 mm` Z clear)* | `30.6` | **`34.8`** | `+4.2 g` (eliminates co-planar bottom-web overlap!) | **`PASS` (`findings: []`, `spread=0.0`, `gauge=2.54 mm`)** |

- **Why bending stiffness holds:** U-channel bending stiffness ($I_{yy}$) is dominated by the top/bottom **flanges**, while alternating diagonal truss struts (`rib_mm = 4.6–4.8 mm`, `fillet_r = 2.0–2.1 mm`) carry shear cleanly along the neutral axis with `≥ 3t` bend setback and `≥ 8 mm` bore margins.
- **Production CAD SSOT sync (`PO-2`):** `cad/tx101_rc2_g6_proto.py` now reads `L1=140.0`, `L2=155.0`, `wrist=63.7` directly from `cad/tx101_rev33f_ssot.json`; `cad/tx101_g3_bench_rig.py` scaled cleanly (`base=244 mm`, `cheek=220 mm`); `cad/tx101_sheet_nesting.py` verified **all `9/9` flat DXFs (`12` instances)** within **`0.01%–0.11%`** of OCCT 3D B-Rep volumes (`zero_overlap_verified: true`).

### "Warm Precision" Industrial-Design Finish Rules (`$0` Extra BOM Cost)
1. **Exposed brushed/tumble-deburred `5052`/`6061` + Warren-truss windows** — crisp aerospace/camera-rig silhouette revealing internal brass pulleys & harnessed looms with zero clutter.
2. **Matte Charcoal `PETG` shrouds** (rear cowl, base deflector skirt, wrist camera cradle) — softens boxy metal lines, hides dust, and avoids glossy circular rosettes that false-trigger CNN face detectors.
3. **Titanium-slate anodized hubs** (instead of loud bright blue) — visually calms the assembly for desk/video presence.
4. **Signature `zk0.bot` Warm Amber (`#FFB74D`) reserved strictly for human touchpoints** (barbed TPU belt plug, tensioner block, J6 divider, witness-pin/E-stop cues) — instant brand identity + intuitive *"service here"* affordances.
5. **`$0`-Cost Camera-Visible `zk0.bot` Branding (No Falling Laser Islands):**
   - **Front base apron (`cad/tx101_base_deflector_skirt.py`):** Molded `0.8 mm` embossed `zk0.bot` on a flat sloped bezel (`base_deflector_front_fdm.step` **`PASS` `gemcad_check_step` `fdm`**, `findings: []`, `0.046%` overhang area).
   - **Upper-arm amber `TPU` plug & rear charcoal `PETG` cowl (`TX-101 zk0.bot`):** Print-bed / embossed marks directly inside the existing filament prints (`$0` marginal cost; swap-filament optional).
   - **Metal frame (`cad/tx101_rc2_g6_proto.py`):** Dedicated non-cut **`ZK0_LASER_MARK`** DXF annotation layer on `flat_6061_turret_side_plate.dxf` (`tx101_sheet_nesting.py` verified `9/9` DXFs unaffected) + surface fiber-laser-mark callout on the distal forearm cheeks (`zk0.bot`, right-side-up on both sides). Avoided through-cut letter stencils on thin ribs to prevent falling islands (`o`, `b`, `0`) and sharp stress risers (`forearm_u_channel_5052.step` stays `findings: []`).
