# TX-101 Stage-2 `Concept C-Rev2.11` Firmware Limits & Physical Bench Commissioning Contract

> **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · `physical_bench_signoff_complete = false`
> **Auto-Generated From:** [`simulation/concept_c_rev211_physics_results.json`](../simulation/concept_c_rev211_physics_results.json), [`docs/concept_c_rev211_hardware_kit.json`](concept_c_rev211_hardware_kit.json), and [`docs/concept_c_rev211_part_schedule.json`](concept_c_rev211_part_schedule.json) (`10/10` deterministic contract invariants PASS; machine-readable contract at [`docs/concept_c_rev211_commissioning_contract.json`](concept_c_rev211_commissioning_contract.json)).

---

## 1. Firmware Continuous Torque & Slew Caps (`65 °C` Internal Dome Screening)

- **Geometry & Mass Lock:** `L1 = 161.3 mm`, `L2 = 182.0 mm`, `L3 = 130.5 mm`, `R = 473.8 mm`, `J2_Z = 216.0 mm`, coaxial coupling `c = 0.5455`, exact OCCT mass `10.244 kg` (`99` solids, `46` modeled COTS, `123` unmodeled `G6` hardware pcs/arm).
- **Mandatory Bench Clamping & Keep-Out:** `4× M6` base-plate bench clamp bolts **required for all powered operations** (unclamped static tip margins: `+107.28 mm` unloaded / `+86.57 mm` w/ `500 g` inside `R = 136 mm`). Maintain `r_clear >= 145 mm` open-tabletop keep-out zone around the `Ø272 mm` saucer.

| Axis / Limit | Firmware Continuous Cap | `500 g` Screening Peak / Util | Mandatory Enforcement Policy |
| :--- | :---: | :---: | :--- |
| **`J1` Base Slew** | **`2.57 N·m`** | `1.00 s` = `2.608 N·m` (**BLOCKED**) · `1.10 s` = `2.155 N·m` (`83.9%`) · **`>= 2.80 s` SLS** = **`0.333 N·m`** (`0.3987 <= 0.40 m/s`) | Firmware rejects `90°` slew `< 1.10 s` (motor floor) and enforces **`>= 2.80 s`** under ISO/TS 15066 `0.40 m/s` SLS. |
| **`J2` Coupled Shoulder Drive** | **`4.62 N·m`** | `82.3%` (`3.801 N·m`, `SWB-01` `2.84×`) | Coupled coaxial tendon (`c = 0.5455`); active decel before `SWB-01` brake drop. |
| **`J3` Elbow Drive** | **`4.47 N·m`** | `66.1%` (`2.954 N·m`, `SWB-01` `3.72×`) | Coaxial `AMT212D-V` slip observer trips at **`>= 2.5°`**. |
| **`J4` Wrist Pitch** | **`1.13 N·m`** | `78.1%` (`0.882 N·m`) | Unbraked axis — measure power-loss droop during `G4/G9` bench bring-up. |
| **`J5` Wrist Roll** | **`0.45 N·m`** | `34.7%` (`0.156 N·m` @ `25 mm` eccentric `500 g`) | Standard `24 V` current limit. |
| **`J6` Gripper Pinch & Foldback** | **`<= 0.60 N·m` / `<= 10.7 N/jaw` / `<= 1.2 W`** | `2.06 N/cm²` (`<< 180`), `41.8 °C <= 51.0 °C` | Hardware peak + continuous current limit mandatory; `G11-FTO strain-gauge (LPS28DFW strictly lab-only)`. |

---

## 2. ISO/TS 15066 `H3` Safety Supervision & Workspace Zoning

- **Hardware Supervision:** Dual-channel **PL d SLS/STO required** (`True`).
- **Velocity Caps:** `<= 0.4 m/s` general collaborative work (`Hand 3D = 84.85 <= 280 N`; non-singular unreduced `248.85 <= 280 N`), **`<= 0.15 m/s`** constrained tabletop Z-pinch (`98.08 <= 140 N`) & skull/forehead zones (`121.86 <= 130 N`; recommend `<= 0.13 m/s` in head-reachable space).
- **Excluded Zones (Must Be Blocked in `G4/G9` Safety Config):** ISO/TS 15066 Face (`65 N`, requires `<= 0.113 m/s`) and rigid vertical-fixture clamping corridors.
- **E-Stop & Manual Release:** Controlled active decel (DRV8873H + 28-30 V brake chopper) prior to passive SWB-01 brake drop on non-catastrophic stops. Manual release: 24 V battery-backed manual-release circuit (ISO 10218-1) or radial manual-release brake option; stock SWB-01 has no mechanical lever.

---

## 3. Physical Bench Acceptance Gate Matrix (`G2–G15 OPEN`)

| Gate | Status | Subsystem | Required Bench Pass Criterion (Before Closing Gate) |
| :--- | :---: | :--- | :--- |
| **`G2 / G3`** | **`OPEN`** | Gates PowerGrip GT3 Belts & Ø18 mm Elbow Backside Idler | Zero tooth-jump across steady loads (110.6/84.4/140.6 N), forward E-stop slams (314.1/523.6 N), and back-drive slip upper bounds (478.9/798.1 N) on 414-3MGT-09 / 360-3MGT-09 / 426-3MGT-15 with >=6 teeth in mesh, Ø18.0 mm smooth flat roller TIR <= 0.05 mm (2× 625-2RS + Class 10.9 M5 shoulder bolt), and zero bolt slip. |
| **`G4 / G9`** | **`OPEN`** | PL d Dual-Channel SLS/STO, Coaxial Slip Observer & SWB-01 Release | Hardware dual-channel SLS/STO enforces <=0.40 m/s work / <=0.15 m/s pinch-skull caps (J1 cubic slew >=2.80 s); coaxial AMT212D-V slip observer trips deterministically at >=2.5 deg; 24 V battery-backed SWB-01 manual release verified per ISO 10218-1; unbraked J4 (0.882 N·m w/ 500 g) power-loss droop measured and bounded. |
| **`G5 / G10`** | **`OPEN`** | Full-Load 500 g Thermal Soak (Dome, Passive J1 Base & J6 Sleeve) | Under continuous 500 g duty cycle in 25-35 C room ambient: (a) forced-air dome at 34.3 W I^2R load stays <=65 C internal air / <=85 C ferrite (escalate 40×10 -> 40×20 mm high-SP fan if hot spots approach 65 C); (b) unventilated base_shell J1 GM8724 stays within insulation class; (c) 2-piece 6061-T6 j6_motor_sleeve + TIM/grease bridge stays <= 51.0 C (ISO 13732-1) at 1.2 W hold foldback. |
| **`G6`** | **`OPEN`** | Machining Tolerances, Fits & Assembly Verification | All 99 parts conform to H7/js6 bearing fits (6810-2RS Ø65 H7/Ø50 js6, 6804-2RS Ø32 H7/Ø20 js6, 4x F684ZZ Ø9 H7 + pre-G6 S4B-2 2x MR74ZZ Ø6.985 +/-0.010 mm POM press-fit), 9/9 flat laser plates match 0.0000% DXF parity, split clamshell guards assemble tool-free with ISO 13857 Table 4 slot depth (>= 14.2 mm flush-bolted; 14.30 mm nominal ahead of 14T pinion), and all 4× M6 bench clamp bolts + 6× Ø3 mm dowel pins engage cleanly. |
| **`G11 / G15 / COO`** | **`OPEN`** | Tactile Calibration, Active Brake Chopper & Written USMCA COO | G11-FTO strain-gauge pads calibrated (dead-weight + zero-crush egg <=2.5 N/jaw; LPS28DFW strictly lab-only); G15 28-30 V active brake chopper bounds regen bus below 33.5 V overvoltage latch; written factory COO & custom >=32 mm rear-shaft drawings obtained for Pittman 14203+PLG52, SWB-01, J4-J6 gearmotors (locking J6 winding R for 1.2 W -> 10.7 N), and AMT212D-V. |
