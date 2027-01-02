# TX-101 Stage-2 `Concept C-Rev2.11` — Physical Bench Acceptance Test Cards (`G2–G15 OPEN`)

> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **`physical_bench_signoff_complete = false`** · **Stage-1 Bench Order:** `GO_STAGE1_BENCH_ONLY` *(Founder `HOLD`, zero spend)*
> **Single Source of Truth:** Generated deterministically from [`docs/concept_c_rev211_commissioning_contract.json`](concept_c_rev211_commissioning_contract.json) via [`software/tx101_concept_c_rev211_bench_grader.py`](../software/tx101_concept_c_rev211_bench_grader.py). Zero fabricated bench readings and zero pricing — every measurement cell remains `MEASURED_TBD` until real hardware tests run.

---

## 1. Provenance & Submission Rules (Anti-Spoofing Fence)

To grade a real prototype bench campaign, fill out a JSON log from the blank template (`python software/tx101_concept_c_rev211_bench_grader.py --template`) and run:

```bash
python software/tx101_concept_c_rev211_bench_grader.py --grade <measured_bench_log.json>
```

The grader **strictly refuses** to flip `stage2_full_metal_ready = true` unless ALL of the following hold:
1. `evidence_type == "physical_bench_measured"` and `is_synthetic == false` (templates and simulated runs are rejected).
2. Non-empty, non-`TBD` `operator`, `serial_or_unit_id`, and `date_utc` fields are recorded.
3. Every one of the `5` physical gate blocks carries a valid 64-hex `raw_log_sha256` pointing to archived oscilloscope/thermistor/CMM/load-cell captures.
4. All `5/5` physical gate blocks pass every contract bound below with zero exceptions.

---

## 2. Executable Physical Bench Test Cards (`5` Gate Blocks)

### Card 1 — `G2 / G3`: Gates PowerGrip GT3 Belts & `Ø18.0 mm` Elbow Backside Idler

| Field (`g2_g3_belts_and_idler`) | Contract Pass Criterion | Measured Value | Raw Log SHA-256 |
| :--- | :--- | :---: | :---: |
| `belts_tested` | All `3` ISO 13050 belts: `414-3MGT-09`, `360-3MGT-09`, `426-3MGT-15` | `MEASURED_TBD` | `MEASURED_TBD` |
| `zero_tooth_jump_steady` | `true` across `110.6 / 84.4 / 140.6 N` steady loads | `MEASURED_TBD` | `MEASURED_TBD` |
| `zero_tooth_jump_estop_slam` | `true` across `314.1 / 523.6 N` forward E-stop brake slams | `MEASURED_TBD` | `MEASURED_TBD` |
| `zero_tooth_jump_backdrive_slip` | `true` across `478.9 / 798.1 N` back-drive slip upper bounds | `MEASURED_TBD` | `MEASURED_TBD` |
| `min_teeth_in_mesh` | `>= 6` teeth on every `20T` / `24T` driving pinion | `MEASURED_TBD` | `MEASURED_TBD` |
| `elbow_roller_tir_mm` | `<= 0.05 mm` TIR on ground `Ø18.0 mm` sleeve (`2× 625-2RS`) | `MEASURED_TBD` | `MEASURED_TBD` |
| `zero_shoulder_bolt_slip` | `true` on Class 10.9 `M5` shoulder bolt in `5.80 mm` G6 vertical slot (`z_i = 18.60..24.40 mm` per `S3` exact `b_bot = -pi/2 - phi_bot`) | `MEASURED_TBD` | `MEASURED_TBD` |

### Card 2 — `G4 / G9`: Hardware PL d SLS/STO, Coaxial Slip Observer & `SWB-01` Release

| Field (`g4_g9_safety_sls_and_brakes`) | Contract Pass Criterion | Measured Value | Raw Log SHA-256 |
| :--- | :--- | :---: | :---: |
| `hardware_pl_d_sls_sto_verified` | `true` (dual-channel hardware PL d SLS/STO active) | `MEASURED_TBD` | `MEASURED_TBD` |
| `measured_work_sls_tcp_mps` | `> 0` and `<= 0.40 m/s` general work zone | `MEASURED_TBD` | `MEASURED_TBD` |
| `measured_pinch_skull_sls_tcp_mps` | `> 0` and `<= 0.15 m/s` tabletop Z-pinch / skull zone | `MEASURED_TBD` | `MEASURED_TBD` |
| `measured_j1_cubic_slew_s` | `>= 2.80 s` (`90°` cubic smoothstep, `v_peak <= 0.40 m/s`) | `MEASURED_TBD` | `MEASURED_TBD` |
| `measured_coax_slip_trip_deg` | `> 0` and `<= 2.5°` deterministic `AMT212D-V` slip trip | `MEASURED_TBD` | `MEASURED_TBD` |
| `swb01_24v_battery_manual_release_verified` | `true` (`24 V` battery-backed ISO 10218-1 release circuit) | `MEASURED_TBD` | `MEASURED_TBD` |
| `swb01_hold_fos_j2` / `swb01_hold_fos_j3` | `>= 2.0×` each (nominal screening `2.84× / 3.72×`) | `MEASURED_TBD` | `MEASURED_TBD` |
| `unbraked_j4_power_loss_droop_bounded` | `true` (measured & bounded w/ `500 g` payload, `0.882 N·m`) | `MEASURED_TBD` | `MEASURED_TBD` |
| `bench_clamped_4x_m6` | `true` (`4× M6×20` Class 10.9 SHCS torqued tight) | `MEASURED_TBD` | `MEASURED_TBD` |

### Card 3 — `G5 / G10`: Full-Load `500 g` Thermal Soak (Dome, Passive `J1` Base & `J6` Sleeve)

| Field (`g5_g10_thermal_soak`) | Contract Pass Criterion | Measured Value | Raw Log SHA-256 |
| :--- | :--- | :---: | :---: |
| `room_ambient_c` | `>= 25.0 °C` room ambient during soak (`25–35 °C` envelope) | `MEASURED_TBD` | `MEASURED_TBD` |
| `dome_load_w` | `>= 34.3 W` continuous `I²R` dome heat load | `MEASURED_TBD` | `MEASURED_TBD` |
| `measured_dome_internal_air_c` | `>= room_ambient_c` (`>= 25.0 °C`) and `<= 65.0 °C` internal dome air (blocks open/shorted thermistor; escalate to `40×20 mm` fan if tight) | `MEASURED_TBD` | `MEASURED_TBD` |
| `measured_ferrite_magnet_c` | `>= room_ambient_c` (`>= 25.0 °C`) and `<= 85.0 °C` ferrite motor magnet ceiling | `MEASURED_TBD` | `MEASURED_TBD` |
| `j1_passive_base_within_insulation_class` | `true` (unventilated `base_shell` `J1` `GM8724` soak) | `MEASURED_TBD` | `MEASURED_TBD` |
| `j6_hold_power_w` | `> 0` and `<= 1.2 W` grasp-hold foldback cap | `MEASURED_TBD` | `MEASURED_TBD` |
| `measured_j6_sleeve_c` | `>= room_ambient_c` (`>= 25.0 °C`) and `<= 51.0 °C` (ISO 13732-1 touch limit on `6061-T6` sleeve) | `MEASURED_TBD` | `MEASURED_TBD` |

### Card 4 — `G6`: Machining Tolerances, Fits & Verified ROM Assembly Check

| Field (`g6_machining_fits_and_assembly`) | Contract Pass Criterion | Measured Value | Raw Log SHA-256 |
| :--- | :--- | :---: | :---: |
| `all_99_parts_inspected` | `true` (`99/99` parts verified against [`docs/concept_c_rev211_part_schedule.json`](concept_c_rev211_part_schedule.json)) | `MEASURED_TBD` | `MEASURED_TBD` |
| `bearing_fits_h7_js6_verified` | `true` (`6810-2RS Ø65 H7/Ø50 js6`, `6804-2RS Ø32 H7/Ø20 js6`, `4× F684ZZ Ø9 H7` + `S4B-1` `wrist_flange` counterbores & `S4B-2` `2× MR74ZZ` `Ø6.985 ±0.010 mm` blind POM press-fit pockets) | `MEASURED_TBD` | `MEASURED_TBD` |
| `flat_laser_plates_9_of_9_verified` | `true` (`9/9` flat 6061-T6 plates match `0.0000%` DXF parity) | `MEASURED_TBD` | `MEASURED_TBD` |
| `iso13857_slot_depth_mm` | `>= 14.2 mm` true flush-bolted (`S4D` `14.22..14.38 mm` WC / `14.30 mm` nominal ahead of `14T` central rack pinion, `3.4 mm` front slot; `7.11×` ISO 13857 Table 4 `2.0 mm` min) | `MEASURED_TBD` | `MEASURED_TBD` |
| `bench_clamps_4x_m6_and_dowels_6x_verified` | `true` (`4× M6` base ears + `6× Ø3×12 mm` ISO 2338 dowels) | `MEASURED_TBD` | `MEASURED_TBD` |
| `verified_j3_rom_deg_min` / `verified_j3_rom_deg_max` | `<= -115.0°` and `>= +115.0°` (`±2.01 rad` verified elbow ROM incl. pre-G6 `S3` `fore.f_shell_hi/lo` `X = 54.0..149.0 mm` clearing raised `z_stad = 18.60..24.80 mm` guard at `q3 = -115°` by `+0.756 mm`) | `MEASURED_TBD` | `MEASURED_TBD` |

### Card 5 — `G11 / G15 / COO`: Tactile Calibration, Active Brake Chopper & Written USMCA COO

| Field (`g11_g15_coo_tactile_chopper`) | Contract Pass Criterion | Measured Value | Raw Log SHA-256 |
| :--- | :--- | :---: | :---: |
| `g11_fto_strain_gauge_calibrated` | `true` (dead-weight + self-friction tare via [`tools/tactile-cal/index.html`](../tools/tactile-cal/index.html)) | `MEASURED_TBD` | `MEASURED_TBD` |
| `tactile_production_sensor` | Exactly `"G11-FTO"` (`LPS28DFW` strictly lab-only — rejected by grader) | `MEASURED_TBD` | `MEASURED_TBD` |
| `measured_egg_soft_close_n_per_jaw` | `> 0` and `<= 2.5 N/jaw` zero-crush fragile grasp | `MEASURED_TBD` | `MEASURED_TBD` |
| `measured_j6_max_pinch_n_per_jaw` | `> 0` and `<= 10.7 N/jaw` hardware pinch cap (`<< 140 N`) | `MEASURED_TBD` | `MEASURED_TBD` |
| `measured_chopper_peak_bus_v` | `> 24.0 V` and `< 33.5 V` (`28–30 V` active brake chopper verified via [`tools/chopper-calc/index.html`](../tools/chopper-calc/index.html)) | `MEASURED_TBD` | `MEASURED_TBD` |
| `written_usmca_coo_and_shaft_drawings_on_file` | `true` (written COO & `>= 32 mm` rear-shaft drawings for Pittman/SWB-01/J4–J6/AMT212D-V) | `MEASURED_TBD` | `MEASURED_TBD` |
| `j6_winding_r_locked_for_1p2w_10p7n` | `true` (`Ø20×36 mm` `J6` winding `R`/ratio verified for `1.2 W` → `10.7 N`) | `MEASURED_TBD` | `MEASURED_TBD` |

---

## 3. Related Stage-2 Artifacts

- Offline interactive bench entry & JSON exporter: [`tools/rev211-bench-dashboard/index.html`](../tools/rev211-bench-dashboard/index.html)
- Single-hub navigation: [`docs/concept_c_rev211_release_index.md`](concept_c_rev211_release_index.md)
- Firmware limits & commissioning contract: [`docs/concept_c_rev211_commissioning_contract.md`](concept_c_rev211_commissioning_contract.md) & [`docs/concept_c_rev211_commissioning_contract.json`](concept_c_rev211_commissioning_contract.json)
- Step-by-step `99/99`-part build sequence: [`docs/concept_c_rev211_assembly_runbook.md`](concept_c_rev211_assembly_runbook.md)
- Maintenance & `19`-bin field spares: [`docs/concept_c_rev211_maintenance_and_spares.md`](concept_c_rev211_maintenance_and_spares.md)
