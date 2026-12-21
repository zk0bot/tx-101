# TX-101 RC2 — Supply Chain & Sourcing Analysis

**Scope:** Verified vendor pricing, real-time stock realities, Texas/US regional sourcing, and explicit open procurement gates derived strictly from the RC2 BOM audit and patch record. Every figure absent from the verified record is explicitly marked **OPEN GATE**.

---

## 1. Regional Sourcing Strategy (Verified Vendor Claims)

TX-101 prioritizes commodity US/North American distribution channels so single-unit and small-batch builders avoid bespoke actuator lead times:

- **SendCutSend (Arlington, TX — ISO-9001 facility at 640 107th St, Arlington, TX 76011):** Verified for `6061-T6` flat laser cutting and `5052-H32` sheet-metal bending (SendCutSend explicitly does **not** bend `6061-T6`, matching RC2's `F1` alloy split). Free US shipping over `$39`. Note: orders auto-route across Reno/Paris KY/Arlington rather than guaranteeing local fulfillment. Exact part pricing is **OPEN GATE G6** (requires exported DXF/STEP files).
- **Mouser Electronics (Mansfield, TX — 1000 N. Main Street, Mansfield, TX 76063):** Verified hub for TI drivers (`DRV8873HPWPR` / `DRV8874PWPR`), `LAUNCHXL-F280049C` (`$73.62`, verified in stock), and industrial electronics. Note: `EK-TM4C123GXL` is non-stocked at Mouser (`12-week` lead) but stocked at DigiKey (`$25.70`, verified in stock).
- **DigiKey / Newark / Adafruit / Smooth-On (US domestic):** Verified channels for `LPS28DFW` / `TCA9548A` (`$15.01` DigiKey), `LDT0-028K` piezo film (`$6.78 @ qty 1`, Newark `#27AC7261`, `4,787` in stock), and Smooth-On `Dragon Skin 10 NV` (`$40.12` per `2 lb` trial unit, casts dozens of pads).

---

## 2. Verified Component Pricing vs. Open Procurement Gates

| Subsystem | Verified Part / Class | Verified Price Evidence | Open Gate / Risk |
|---|---|---|---|
| **Flat Plates (`6061-T6`) & Bent Channels (`5052-H32`)** | SendCutSend laser-cut + bent sheet metal | `$55–$85` plates + `$30–$50` channels (consistent with published `$9.41–$9.90/part` benchmarks) | **OPEN GATE G6:** Exact quote blocked until DXF/STEP files exist. |
| **Primary Motors `J1–J3` (×3)** | Branch A: low-Kv industrial ferrite (`50.4:1`, `Kt ≥ 0.058 N·m/A`); Branch B fallback: `IG-42 1:24` | Encoder-equipped `IG-42` baseline: `$83.89–$85.65 ea` (`$252–$257` for 3 at SuperDroid); bare non-encoder `$46 ea` (`$138` for 3) | **OPEN GATE G3:** Named SKU with factory rear brake+encoder shaft, vendor datasheet (`R_m`, `Kt`, `I₀`, magnet material), and 4-wire bench verification. |
| **Wrist & Gripper Motors `J4–J6` (×3)** | `28 mm` `24 V` planetary gearmotors + backdrivable planetary `J6` | `28 mm` encoder-equipped `$28.99 ea` (RobotShop); corrected 3-motor basket `$90–$150` | **OPEN GATE G13:** Orderable SKUs + stock checks + `45 °C` thermal soaks for `J4` (`≥ 1.065 N·m` bare / `1.1483 N·m` full-dress), `J5`, and `J6` (`≥ 11.04 N/pad` @ `μ = 0.5`). |
| **Holding Brakes `J2/J3` (×2)** | `24 V` spring-applied (`0 W` hold, non-PM) friction brakes | Class exists (Warner Electric FSB/XS series, `≥ 0.25–0.5 N·m`), quote-only through Motion/Purvis; budget `$60–$110` unproven | **OPEN GATE G2:** Named orderable SKU, quote, datasheet proof of spring-applied topology, and rear-shaft stack-up fit with `S1` motor-shaft encoder. |
| **Encoders (`J1–J6`)** | `AMT21` class RS-485 absolute (`J1–J3` min) + retained `J1–J3` motor-shaft incremental | Prior `AMT102-D0500-I5000-S` (`$31.08`) is excluded as joint sensor; `CUI-313x` cables separately priced | **OPEN GATE G10:** Captured stock check on `AMT21`-class parts + frozen orderable SKUs and cables for `J1–J6`. |
| **Motor Drivers & 6-Ch Carrier PCB** | `DRV8873HPWPR` (#1, 24-HTSSOP) → `DRV8874PWPR` (#2) → `DRV8243H-Q1` (#3) | IC baseline `$2–$3 ea` class; custom 6-ch PCB fab + SMT unpriced | **OPEN GATE G8:** Captured `≥ 20 pcs` stock check for `DRV8873HPWPR` + quoted 6-ch PCB fab/SMT + `RθJA ≤ 35 °C/W` thermal layout verification. |
| **Main Controller** | `STM32G474RE` class or `LAUNCHXL-F280049C` (`$73.62` Mouser) / `EK-TM4C123GXL` (`$25.70` DigiKey) | `$26–$74` (RS-485 transceiver separately priced) | **OPEN GATE G8:** Finalize controller + RS-485 transceiver BOM line. |
| **E-Stop + Safety Relay** | In-stock NC latching E-stop + dual-channel `24 V` force-guided safety relay | `$55–$90` budget (`SB115-105-G` at `$39.50` is **backordered to April 2027** and excluded) | **OPEN GATE G4:** Captured distributor listings for in-stock substitutes. |
| **Bearings, Belts & Fasteners** | `2× 6808-2RS` (`$19.99–$29.65 ea`), `F688-2RS` (`~$1.86–$13.98 ea`), `HTD-3M-324` GT3 belts, Viton V-rings | Corrected kit allowance `$70–$120` | **OPEN GATE G6 / G12:** Final belt & fastener count from production CAD. |
| **Power Bus & Regen Protection (`E5`)** | `18 V → 24 V ± 5%` `≥ 15 A` boost, `28–30 V` active chopper, `SMCJ26A`, `≥ 4,700 µF` (`≥ 50 V`) bank | Base harness `$45–$75`; `G15` protection hardware unpriced | **OPEN GATE G15:** Orderable part list + oscilloscope verification. |
| **Tactile Stack (`Gp3/Gp4`)** | `10× LPS28DFW`, `TCA9548A` (`$15.01`), `2× LDT0-028K` (`$6.78 ea`), wrist daughter PCB, `Dragon Skin 10 NV` (`$40.12` trial) | `~$70–$115+` per gripper (wrist PCB fab unpriced) | **OPEN GATE G11:** Final `LPS28DFW` unit pricing + daughter PCB quote + bench calibration. |
| **Station Completeness Items** | `20 V / 8 Ah` battery (`$95–$159`), Jetson Orin Nano Super (`$399`), 2–3 cameras (`≥ $48–$104+`), leader arm (`≈ $108`), spares (`~$115–$120`), shipping/tax (`$60–$100`) | `+$660–$820+` priced items (charger, IP54 enclosures, global-shutter camera SKUs, and `G7` software labour unpriced) | Single bottom-up quoted station BOM roll-up due at **`G2/G3/G4/G8/G13/G15`** freeze. |

---

## 3. Rare-Earth-Free Supply-Chain Audit

TX-101 targets rare-earth-free actuators and sensors to eliminate NdFeB supply exposure:

- **Capacitive encoders (`AMT21` / `AMT10` capacitive ASIC class):** Verified magnet-free / rare-earth-free by datasheet.
- **Spring-applied friction brakes:** Copper coil + soft iron + steel springs — rare-earth-free by construction, contingent on **G2** datasheet confirmation that the ordered SKU is strictly spring-applied (not permanent-magnet).
- **Brushed PMDC gearmotors (`J1–J6`):** Overwhelmingly manufactured with ceramic strontium-ferrite magnets, **but per-SKU confirmation is currently OPEN (`G3` / `G13`)** — vendor confirmation of magnet material is mandatory before claiming rare-earth-free compliance at the BOM level.

---

## 4. Honest Cost Envelope

- **Arm-only baseline:** `≈ $750–$1,255+`
- **Working station baseline:** `≈ $1,575–$2,245+` (where the `"+"` explicitly reflects unpriced RC2 additions: custom 6-ch carrier PCB + SMT, wrist piezo daughter PCB, `G15` chopper/TVS/bulk-cap bank, retained motor-shaft + `J4–J6` encoders and cables, RS-485 transceiver, battery charger, IP54 enclosures, global-shutter cameras, and `G7` software engineering).
