# TX-101 — `G6` Hybrid Manufacturing, Hollow-Shaft Routing & Environmental Sealing Notes

> **Status: `PRE_G6_CAD_SCREENING` — `OPEN GATES G3 / G6 / G10 / G12 / G13`.**
> Experimental open-source hardware (**not ISO/FCC/CE/UL certified**). Zero invented SKUs or prices; zero binary CAD blobs committed. All dimensions and clearances remain provisional until `G2`/`G3`/`G13` freeze vendor datums.

---

## 1. Hybrid Manufacturing Policy (`v1-Core` Default + `v1-Pro-Hubs` Optional)

TX-101 deliberately separates **structural links** (where flat laser-cut sheet metal wins on cost and global reproducibility) from **coaxial bearing seats** (where ISO H7 concentricity governs multi-week belt/bearing life):

| Tier | Parts Included | Process & Bearing Fit Strategy | Target Builder |
|---|---|---|---|
| **`v1-Core` (Default)** | All `9` flat/bent aluminum parts (`12` inst across `12×24 in` `0.187"` `6061-T6` + `12×12 in` `0.100"` `5052-H32`) + FDM PETG/TPU | Laser/waterjet + 90° press brake (`±0.25 mm/flange` bend drift absorbed in clearance design); flanged bearings (`F688-2RS`), hand-reaming, or retaining compound on raw laser bores | Any solo builder or community contributor with **zero CNC access** |
| **`v1-Pro-Hubs` (Optional Drop-In)** | **Only `2` single-setup flat `6061-T6` parts** — [`../cad/tx101_cnc_bearing_hubs.py`](../cad/tx101_cnc_bearing_hubs.py) | Simple 3-axis 2.5D CNC: **`j1_hollow_turret_hub_cnc`** (`103.36 g`, `Ø52.00 +0.030/-0.000` H7 `6808-2RS` pocket + `Ø44.00` hollow bore + `6× M4` `PCD 68.0`) & **`j2j3_coaxial_bearing_hub_cnc`** (`25.38 g`, `Ø16.00 +0.018/-0.000` H7 `F688-2RS` pocket + `R=23.0 mm` witness ear) | Builders with local CNC access seeking maximum bearing life & lowest runout |

- **Empirical promotion gate (`G3` / `G6`):** Promote `v1-Pro-Hubs` from optional to mandatory for multi-week continuous duty **only** if `v1-Core` laser bores + retaining compound exceed **`0.10 mm` radial runout** or produce measurable **`48 h` `HTD-3M-324` belt-tension ripple** on the `G3` bench rig.
- **Exact datum compatibility:** Both CNC hubs share `1:1` bearing bores and witness datums (`J1`: `42.0 mm` outside `Ø82 mm` flange; `J2/J3`: `R=23.0 mm`, `0.947° ≤ 1.0°` WC) with [`../cad/tx101_rc2_g6_proto.py`](../cad/tx101_rc2_g6_proto.py); OpenCASCADE verification passed **`4/4` valid solids, `0.0 mm³` overlap** ([`../cad/README.md`](../cad/README.md) §13).

---

## 2. Hollow-Shaft Cable Routing (`J1` `220°` & `J5` `320.0°`)

External harness loops (`cab_*`) produced **`22.87%` unguarded pose collisions** before the `G12` software keep-out was enabled. Routing along the two widest rotary axes eliminates snagging and cyclic bend fatigue:

1. **`J1` Base Turret (`220°` span):** Route switched `24 V` motor power + shielded `5 V` encoder/home trunk vertically through the **`Ø44.0 mm` hollow bore** of `j1_hollow_turret_hub_cnc` (with flared FDM/rubber anti-chafe grommets at both metal edges and a helical service loop ≥ `10×` outer bundle diameter).
2. **`J5` Wrist Roll (`320.0°` span):** Use high-flex fine-strand silicone/PTFE wire routed near the `J5` centerline with strain-relieved clamps on both sides.
3. **Mandatory `P-4` / `G11-FTO` signal separation:** Never run raw high-Z `LDT0-028K` piezo leads or unbuffered strain-gauge microvolt signals across `J5` alongside `24 V` PWM power conductors — mount the CMOS/JFET buffer, comparator, and bridge ADC on the distal-to-`J5` daughter PCB per [`g11_fto_signal_chain_notes.md`](g11_fto_signal_chain_notes.md).

---

## 3. Modular Wrist Quick-Disconnect (`XT30` + Shielded Digital Bus)

To turn `J6` into a fast, field-swappable tool interface (e.g., swapping the default **backdrivable planetary revolute `J6`** against the optional **`j6_ls_tr8x8_pom` `J6-LS`** screened in [`../software/tx101_gripper_trade_study.py`](../software/tx101_gripper_trade_study.py)) without opening the base:

- **Power connector:** Generic keyed **`XT30`** plug/receptacle pair carrying switched `24 V` gripper drive power (separate from the signal harness; zero proprietary OEM latch or trade dress).
- **Signal connector:** Keyed shielded digital plug carrying `RS-485` / `I²C` / `ISR_N` + `GND` + `5 V` (strain-relieved directly to the wrist bracket so cable tug never loads PCB solder pads).
- **Hot-swap safety rule:** Always assert E-stop / `24 V` bus off before disconnecting or swapping the wrist module.

---

## 4. Environmental Sealing & `TPU` Pivot Dust-Boot Clearances (`G12`)

Continuous garage operation exposes greased joints to sawdust, metal fines, and lint. Current defenses cover the `F2` belt window ([`../cad/tx101_belt_access_cover.py`](../cad/tx101_belt_access_cover.py)) and base-flange cube traps ([`../cad/tx101_base_deflector_skirt.py`](../cad/tx101_base_deflector_skirt.py)); add low-force **`TPU 95A` accordion gaiters / CV-style dust boots** over the remaining exposed pivot gaps at `G6` freeze:

| Joint / Interface | Protection Goal | Clearance / Packaging Rule |
|---|---|---|
| **`J2` / `J3` inner pivot gaps** | Shield `F688-2RS` faces & coaxial belt entry from grit | Flexible bellows wall `0.8–1.2 mm` (`TPU 95A`), zero hard pinch lips, must not stall `F3 +97°` elbow fold relief or `±5.0°` witness-pin window access |
| **`J4` wrist clevis pivot** | Protect wrist bearing faces & `J5` harness bend | Low-torque boot clearing **`J4 +120°`** range & `wrist_cam_cradle_fdm` `70° × 50°` FOV cone (`+21.85°` bezel margin) |
| **Maintenance access** | Zero-tool visual inspection | Split/zip-tie boot cuffs so `0/24/48 h` belt-tension & witness-pin checks never require cutting adhesive |

---

## 5. Actuator Choice Note: Rare-Earth-Free Ceramic Ferrite vs. Induction

For clarity against EV drivetrain comparisons (e.g., AC induction vs. NdFeB permanent magnet):

- **Why AC induction is rejected for TX-101 v1:** Induction motors need slip and continuous magnetizing current to create rotor flux. Holding a `500 g` tabletop payload at **`0 RPM`** turns 100% of input power into stator + rotor heat (conflicting with the `55 °C` garage thermal ceiling and `129.6 Wh` battery envelope), small `< 100 W` units suffer poor efficiency, and no `24 V` `42 mm` COTS induction gearmotor ecosystem exists.
- **Why ceramic strontium-ferrite brushed PMDC wins (`G3` default):** Iron-oxide ferrite magnets eliminate **rare-earth NdFeB exposure** while providing permanent rotor flux at **`0 W` magnetizing loss**, low cost, simple `DRV8873` H-bridge control, and abundant local supply. *(See [`g3_readiness_packet.md`](g3_readiness_packet.md) and [`ip_legal_and_fto_screening.md`](ip_legal_and_fto_screening.md).)*

---

## 6. `G0-IP` & Safety Check

- Generic standard connectors (`XT30`, keyed PCB headers), public-domain bearing/fastener geometry, permissive tooling only (`Apache-2.0`).
- All items remain **`PRE_G6_CAD_SCREENING`** pending `G3` motor/shaft freeze, `G6` runout coupon measurements, and `G12` harness-cycle soak.
