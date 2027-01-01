# TX-101 Stage-2 `Concept C-Rev2.11` Cable Harness, Pinout & `Ø36 / Ø20 mm` Umbilical Fill Audit

> **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · **Zero fabricated connector SKUs or vendor quotes.**
> **Auto-Generated From:** [`software/tx101_concept_c_rev211_harness_audit.py`](../software/tx101_concept_c_rev211_harness_audit.py) (`7/7` deterministic conduit-fill, voltage-drop, shielding & RS-485 invariants PASS; JSON at [`docs/concept_c_rev211_harness_and_umbilical_spec.json`](concept_c_rev211_harness_and_umbilical_spec.json)).

---

## 1. Umbilical Corridor Fill & Bundle Clearance (`<= 40.0%` Dynamic-Flex Limit)

| Routing Corridor | Clear ID (`mm`) | Bore Area (`mm²`) | Circuits | Wire/Cable Elements | Wire Area (`mm²`) | Conduit Fill (`%`) | Packed OD (`mm`) | Radial Clearance (`mm`) | Min Bend R (`mm`) | Verdict |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Hollow Turret Spindle (Ø36.0 mm ID)** | `36.0` | `1017.88` | `10` | `19` | `103.23` | **`10.14%`** | `14.33` | `+10.83` | `41.6` | **PASS** |
| **Dome Lid Ø20.0 mm Collar w/ 2.0 mm EPDM Grommet (Ø16.0 mm clear ID)** | `16.0` | `201.06` | `6` | `9` | `63.84` | **`31.75%`** | `11.27` | `+2.37` | `41.6` | **PASS** |

---

## 2. `24 V` Power Trunk Voltage-Drop Audit (`65 °C` Copper, `<= 3.0%` Limit)

| Circuit | Gauge | One-Way Run (`m`) | Cont. Current (`A`) | Round-Trip `R @ 65 °C` (`Ω`) | Voltage Drop (`V`) | Drop (`% of 24 V`) | Verdict |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **J1 Pittman GM8724 Motor Power (Stationary Base)** | `18 AWG` | `0.35` | `2.00` | `0.0173` | `0.035` | **`0.14%`** | **PASS** |
| **J2 Pittman 14203 Motor Power** | `16 AWG` | `0.45` | `4.50` | `0.0140` | `0.063` | **`0.26%`** | **PASS** |
| **J3 Pittman 14203 Motor Power** | `16 AWG` | `0.45` | `4.50` | `0.0140` | `0.063` | **`0.26%`** | **PASS** |
| **J2 & J3 SWB-01 Rear Holding Brakes** | `22 AWG` | `0.50` | `0.50` | `0.0623` | `0.031` | **`0.13%`** (`0.26%` @ `12 V` hold) | **PASS** |
| **Dome 40×10 mm 24 V Cooling Fan** | `24 AWG` | `0.45` | `0.15` | `0.0892` | `0.013` | **`0.06%`** | **PASS** |
| **J4 Wrist Pitch Gearmotor Power** | `20 AWG` | `0.90` | `1.50` | `0.0706` | `0.106` | **`0.44%`** | **PASS** |
| **J5 Wrist Roll Gearmotor Power** | `22 AWG` | `1.05` | `0.80` | `0.1309` | `0.105` | **`0.44%`** | **PASS** |
| **J6 Gripper Gearmotor Power (1.2 W Foldback)** | `22 AWG` | `1.15` | `0.35` | `0.1433` | `0.050` | **`0.21%`** | **PASS** |

---

## 3. Half-Duplex RS-485 `AMT212D-V` Bus Headroom (`2 Mbaud / 1 kHz`, `50 µs` Turnaround)

- **Active 4-Encoder Bus (`j2_enc`, `j3_enc`, `j2_out_enc`, `j3_out_enc`, `1.2 m`):** total poll **`360.05 µs`** = **`36.0%`** bus utilization (`<= 80%` budget, **`4`** retries available within `80%` ceiling) — **PASS**.
- **Future 6-Encoder Expansion Bus (`1.5 m`):** total poll **`540.09 µs`** = **`54.01%`** bus utilization (`<= 80%` budget, **`2`** retries available) — **PASS**.

---

## 4. Complete Harness Circuit & Pinout Table (`11` Circuits)

| Circuit | Cond × AWG | OD (`mm`) | Spindle (`Ø36`) | Lid Grommet (`Ø16`) | Shielded | EMI Class & Pinout |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **J1 Pittman GM8724 Motor Power (Stationary Base)** | `2× 18 AWG` | `2.4` | `NO` | `NO` | `NO` | PWM Power (stationary base; excluded from rotating corridors) — M1+, M1- (DRV8873H ch1; terminates inside stationary base_shell) |
| **J2 Pittman 14203 Motor Power** | `2× 16 AWG` | `3.0` | `YES` | `NO` | `NO` | PWM Power (twisted pair) — M2+, M2- (DRV8873H ch2; 24 V PWM) |
| **J3 Pittman 14203 Motor Power** | `2× 16 AWG` | `3.0` | `YES` | `NO` | `NO` | PWM Power (twisted pair) — M3+, M3- (DRV8873H ch3; 24 V PWM) |
| **J2 & J3 SWB-01 Rear Holding Brakes** | `4× 22 AWG` | `1.6` | `YES` | `NO` | `NO` | DC Brake / 12 V PWM Economizer — BRK2+, BRK2-, BRK3+, BRK3- (24 V pull-in / 12 V hold; battery manual-release bus) |
| **Dome 40×10 mm 24 V Cooling Fan** | `2× 24 AWG` | `1.4` | `YES` | `NO` | `NO` | 24 V Aux DC — FAN_24V, FAN_GND (optional tach sense on 3-wire fan) |
| **J4 Wrist Pitch Gearmotor Power** | `2× 20 AWG` | `2.0` | `YES` | `YES` | `NO` | PWM Power (twisted pair) — M4+, M4- (routed through Ø20 mm grommet & 19 mm f_cross_tie clearance) |
| **J5 Wrist Roll Gearmotor Power** | `2× 22 AWG` | `1.6` | `YES` | `YES` | `NO` | PWM Power (twisted pair) — M5+, M5- (wrist_collar pass-through) |
| **J6 Gripper Gearmotor Power (1.2 W Foldback)** | `2× 22 AWG` | `1.6` | `YES` | `YES` | `NO` | PWM Power (current-limited <=10.7 N) — M6+, M6- (hardware peak & continuous current limit mandatory) |
| **AMT212D-V RS-485 Daisy-Chain Trunk (4 Encoders)** | `4× 24 AWG` | `5.2` | `YES` | `YES` | `YES` | Shielded Diff. Data (120 ohm term) — 5V, GND, RS485_A, RS485_B + braid shield (single-point controller star GND); j2_enc, j3_enc, j2_out_enc, j3_out_enc |
| **G11-FTO Dual Strain-Gauge Tactile Bridge Cable** | `6× 26 AWG` | `4.8` | `YES` | `YES` | `YES` | Shielded Low-Level Analog Bridge — EXC+, EXC-, SG_R+, SG_R-, SG_L+, SG_L- + foil/braid shield (G11-FTO default; LPS28DFW strictly lab-only) |
| **J6 Sleeve NTC Thermistor / Spare Shielded Pair** | `2× 26 AWG` | `3.6` | `YES` | `YES` | `YES` | Shielded Thermal Telemetry (G10) — NTC_J6, AGND + shield (validates <=51 C ISO 13732-1 sleeve soak) |

---

## 5. EMI & Bench Routing Controls (`G8 / G10 / G15 OPEN`)

- Keep PWM motor pairs (J2-J6) twisted (>=1 twist per 25 mm) and routed opposite shielded RS-485 & G11-FTO cables inside the Ø36 mm spindle and Ø16 mm lid grommet.
- Terminate RS-485 and G11-FTO shields single-point at the controller star ground (float distal ends to prevent ground loops through 6061-T6 chassis).
- Maintain >=42 mm bend radius on the Ø5.2 mm RS-485 trunk and verify 19.0 mm axial harness clearance behind C-Rev2.11 proximal f_cross_tie (X=62.0 mm).
- Validate RS-485 eye diagram, G11-FTO PWM noise floor, and 28-30 V G15 brake-chopper clamping on live oscilloscope at G8/G10/G15 bench gates.
