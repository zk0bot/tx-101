# TX-101 RC2 — Final Physics-Verified Design Specification

**Status:** Reconciled Release Candidate 2 (`rc2-physics-true-2026-12-20`), incorporating RC2 Patch Addendum (`P-1`–`P-5`) and verified by the MuJoCo 4.2.0 physics campaign ([`simulation/PHYSICS_TRUE_REPORT.md`](simulation/PHYSICS_TRUE_REPORT.md), [`simulation/SIM_VERIFICATION.md`](simulation/SIM_VERIFICATION.md)).
**Important:** RC2 is a **design release candidate**, not a build release. Cutting metal stays blocked until the physical bench gates in [Section 9](#9-gates-to-build-release-g1g15) close with hardware evidence, starting with **G3** (motor bench freeze).

Every quantitative figure in this document is sourced strictly from the RC2 engineering record and verified simulation outputs. Unmeasured or unquoted values are explicitly marked **OPEN**.

---

## 1. Kinematic Envelope & Frame Architecture

TX-101 preserves the full SO-101 kinematic class so policies and datasets remain mechanically compatible:

- **Link geometry & compact desktop envelope:** Rev 3.3f SSOT (`cad/tx101_rev33f_ssot.json`): `L1 = 140.0 mm`, `L2 = 155.0 mm`, wrist `63.7 mm` (`418.7 mm` horizontal max reach; `480 mm` keepout). *(Legacy SO-101 URDF baseline: `L1 = 116.0 mm`, `L2 = 135.0 mm`, TCP `98.4 mm`.)*
- **Founder size-envelope boundary (standing, `2026-12-28`):** Keep TX-101 in the compact **`~42–48 cm`** desktop class. Do **not** stretch TX-101 toward adult human reach (`~65–75 cm`); human-scale / full-room reach is explicitly deferred to a future mobile-base, linear-rail, or `TX-201` tier.
- **Joint ranges:** Full SO-101 ranges preserved across all 6 axes, including mandatory **elbow ±97°** (`194°` span) and **J5 roll −157°..+163° (`320.0°`)**.
- **Primary structure (`F1`):** Boxed `5052-H32` bent aluminum U-channels (`0.100"` stock) + flat `6061-T6` laser-cut turret plates (`0.100"` / `0.187"` stock).
- **Fold relief (`F3`):** Production CAD incorporates clearance relief for `≈ −0.10 mm` self-touch at full `+97°` fold (**OPEN GATE G6**).
- **Sealing & field access (`F2`):** Viton V-ring sealed split belt covers with a split side-access plate for field belt replacement.

---

## 2. Three-Belt Coaxial Drivetrain & Locked Idler

All ratios are parameterized symbolically ahead of the G3 motor freeze (`N_plan = 14` shown as the Branch A baseline):

- **J1 Turret (`D1`):** Turret-mounted brushed PMDC motor driving a timing belt at `N_J1 = 3.0 · N_plan` (`42:1` at `N_plan = 14`).
- **J2 / J3 Coaxial Belts (`D2`):** Active Rev 3.3f enclosed coaxial **`354-3M-6`** timing belts (`118T`, `140.0 mm` centers, `352.0 mm` loop, `2.0 mm` locked jackscrew take-up; Gates GT3-class HNBR or Kevlar-PU near-zero-stretch cords). *(Legacy `116 mm` baseline used `HTD-3M-324` / `322.28 mm` loop — too short for Rev 3.3f.)*
  - `N_total = 3.6 · N_plan` (`50.4:1` at `N_plan = 14`)
  - Exact certified kinematic decoupling:
    - `θ_m2 = N_total · q2` (`50.4 · q2`)
    - `θ_m3 = (2/3) · N_total · q2 + N_total · q3` (`33.6 · q2 + 50.4 · q3`)
  - Coupling factor `c = 48T / 72T = 2/3` (belt ratio invariant under planetary choice).
  - Pulley pitch radii: J2 `72T` (`r = 34.38 mm`), J3 inner `36T` (`r = 17.19 mm`).
- **Open-belt sign lock (`D3`):** Open-belt routing is a hard CAD and firmware requirement. Crossed routing incurs a `2.54×` M2 current penalty and `6.47×` M2 copper loss penalty.
- **Belt tensioning (`F2` / `S4`):** **Rigid locked jackscrew / eccentric idler** (no passive springs). Assembly tension is set to a logged acoustic-frequency target (`f₁ = (1 / 2L) · √(T / λ)`) with a `24–48 h` run-in re-check. Absolute assembly pretension `T0` is an **OPEN GATE G12** deliverable.
- **Peak belt differential tension (`ΔT`):**
  - Whole-task simulation (`μ = 1.2` and `μ = 0.5`): `≤ 64.4–82.1 N` (J2) / `≤ 95.4–96.0 N` (J3).
  - Torque-cap screening bands (`τ ∈ [6.5, 7.67] N·m`): `189–223 N` (J2) / `378–446 N` (J3 inner).
- **Gravity compensation (`D6`):** Deferred; revisit trigger is J2 winding temperature `> 105 °C` during the G3 `45 °C` coupled thermal soak.
- **Bench-backup consumable (`D7`):** Steel capstan (`1/16"` `7×19` MIL-DTL-83420 galvanized carbon cable, `D/d = 28.9`, `SF = 7.53×`) retained only as a bench-backup consumable, not the primary drive.

---

## 3. Motor Branches (Branch A Default; B & C Documented Alternatives)

Motor selection freezes at **G3** via vendor datum verification and 4-wire bench acceptance (Kelvin `R_m`, back-EMF `Ke`, no-load current `I₀` at `24.0 V`, locked-rotor torque at `1/2/3 A`, `45 °C` open-belt coupled thermal soak `< 105 °C` winding, and gearhead shock/backlash check).

| Parameter / Axis | Branch A (**Default**, `M2`) | Branch B (Fallback, `M3`) | Branch C (Documented Alt., `M4`) |
|---|---|---|---|
| **Motor / Ratio** | Low-Kv industrial ferrite, `N_plan = 14` (`50.4:1` J2/J3, `42:1` J1) | Commodity `IG-42 1:24` (`86.4:1` total) † | Commodity `IG-42 1:49` (`176.4:1` total) † |
| **Whole-task `H1` (`μ=1.2` & `μ=0.5`)** | **PASS** (5/5 + 4 strict) | **PASS** (5/5 + 4 strict) | **PASS** (5/5 + 4 strict) |
| **Slew (`H2`, SO-101 ref `4.7 rad/s`)** | `4.69 rad/s` bracket-low rated / `5.41 rad/s` no-load cap (task peak `≤ 1.92 rad/s`) | `6.98 rad/s` rated † | `3.55 rad/s` rated † (**fails 4.7 ref**) |
| **ISO/TS 15066 screening @ `6.2 rad/s` (`280 N` ceiling)** | **PASS**: `244.33 N` coast / `258.63 N` driven (taper); `287.60 N` legacy no-taper | **FAIL driven**: `275.99 N` coast / `317.37 N` driven | **FAIL both**: `389.05 N` coast / `352.11 N` driven |
| **Coast @ `1.4 rad/s`** | `51.75 N` | `58.28 N` | `90.86 N` |
| **Task Thermal (`Tj` peak / `max I_rms/I_cont`)** | `57.59 °C` / `0.201` | `58.36 °C` / `0.301` | `57.44 °C` / `0.191` |
| **Reflected Armature Inertia (`N²`)** | **`1.00×`** (`0.018 kg·m²`) | `2.94×` (`0.0529 kg·m²`) | `12.25×` (`0.2205 kg·m²`) |
| **Static Torque Margin** | `4.72 N·m` cont. (`1.33×` vs `3.55 N·m` static) | `3.153 N·m` cont. (`1.36×` M3 / `1.58×` M2 **coupled**; `0.89×` uncoupled) † | `4.98–5.31 N·m` cont. (distributor vs estimate conflict — **G3 decides**) † |

† *All IG-42 figures are conditional on the G3 vendor datum set and bench measurement. Per Patch `P-3`, Branch A requires bare `Kt ≥ 0.058 N·m/A` and `≥ 0.12 N·m` continuous at `≤ 2.0 A`; all branches require net clamp torque `T1(3.0 A) = N_total · η · Kt · (I_lim − I_0) ≥ 6.0 N·m` (Branch B passes only if bench-measured `I₀ ≤ 0.452 A`).*

---

## 4. Power Electronics, Motor Drivers & Regenerative Bus Protection

- **Motor driver preference (`E1`):**
  1. **`DRV8873HPWPRQ1` (#1 default, active automotive replacement for NRND `HPWPT`):** `150 mΩ` `R_DS(on)`, `10 A` peak, `RθJA = 27.8 °C/W` (TI SLVSET1), `Tj = 111.3 °C` at sustained `3.00 A` in `55 °C` ambient air (`< 125 °C` design ceiling, `150 °C` operating max). 24-HTSSOP footprint charged to the custom 6-channel carrier PCB (**OPEN GATE G8**: `≥ 20 pcs` stock check + `RθJA ≤ 35 °C/W` as-laid-out verification).
  2. `DRV8874PWPR` (#2 backup): `200 mΩ`, `6 A` peak — adequate at `1.85 A` nominal, reaches `152.2 °C` at sustained `3.00 A / 55 °C`.
  3. `DRV8243H-Q1` (#3 backup, hardware-pin H-suffix only; SPI S-suffix `DRV8243SQDGQRQ1` is banned).
- **Motor-space coupled current clamp (`E2`):** Parallelogram form `|τ3| ≤ T1` AND `|τ2 − (2/3)τ3| ≤ T1`, where `T1 = N_total · η · Kt · I_lim` (at `N_plan = 14`, `Kt = 0.065`: `T1 = 7.67 N·m`, `T_sym = 4.60 N·m`, `τ2_grav = 11.73 N·m`). A naive symmetric per-joint box clamp is forbidden.
- **Controller (`E3`):** 6-axis hardware quadrature encoder counting (`STM32G474RE` class, or TI `LAUNCHXL-F280049C` / `EK-TM4C123GXL` + counter ICs + RS-485 transceiver).
- **Protected 24 V Power Bus & E-Stop Topology (`E5` + Patches `P-1` / `P-2`, OPEN GATE G15):**
  - Regulated `24 V ± 5%` (`≤ 25.2 V` max) boost stage (`≥ 15 A` / `360 W`, `18 V → 24 V`) with input/output fusing and inrush/pre-charge limiting sized to the E-stop relay make-current rating.
  - Primary sustained-regen clamp: active `28–30 V` MOSFET brake-chopper shunt (`28.0–28.5 V` nominal turn-on), holding `V_bus < 33 V` (designing to drivers' `37/38 V` operating maxima, not `40 V` abs max).
  - Bulk energy storage: `≥ 4,700 µF` (`≥ 50 V` low-ESR), which alone bounds `1.45 J` regen from `24 V` to `34.5 V`.
  - Secondary fast-transient backup: `26 V` standoff TVS (`SMCJ26A` class: `VBR = 28.9–31.9 V @ 1 mA`; credited only for fast low-energy spikes `< 15 A`, `≈ 31–36 V`; `VC = 42.1 V @ 35.7 A` exceeds `40 V` abs max). Chopper-to-TVS separation (`0.4–0.9 V`) verified on the oscilloscope in G15.
  - **E-stop topology (`P-2`):** The `≥ 4,700 µF` bulk bank, `28–30 V` chopper, and `SMCJ26A` sit **downstream (motor-driver side)** of the E-stop power-cut relay so drivers are never orphaned during regen. A dedicated force-guided pole directly interrupts the `24 V` spring-brake coil rail (fast-decay Zener/TVS flyback — never a bare freewheeling diode) and asserts driver `nSLEEP/DISABLE`.
- **Battery Runtime (`B6`):** Keep-alive hot-swap (ideal-diode OR-ing) covering compute, brake bus, and encoder/controller rail from a `129.6 Wh` usable tool-battery pack (`144–160 Wh` nominal class). **Planning runtime: `~4.3 h` (band `≈ 3.7–5.2 h`)**; `5.64 h` is the labelled base-loads-only (`22.99 W`) upper bound after `0.90` boost efficiency. Per-line budget table is **OPEN** until J4 hold and brake-coil SKUs freeze (`G2` / `G13` / `G15`).

---

## 5. Sensing, Self-Calibration & Health Monitoring

- **Dual-encoder architecture (`S1`, `S5`):**
  - **Position truth of record:** Joint-side **absolute** encoders (`AMT21` class, RS-485) on `J1–J3` minimum. Incremental-only joint sensing (and `AMT102-V` as a joint sensor) is rejected because power loss invalidates joint state.
  - **Redundancy & slip reference:** Motor-shaft incremental encoders on `J1–J3` are explicitly retained to feed `E3` quadrature counters and `S3` slip residuals (rear-shaft stack-up with brake verified in **G2**). `J4–J6` encoder SKUs freeze in **G10**.
- **Exact decoupled slip residuals (`S3`):**
  - `r2 = q2_abs − θ_m2 / N2`
  - `r3 = q3_abs − (θ_m3 / N3 − (2/3) · q2_abs)`
- **Health & quarantine suite (`S3`, `S4`, OPEN GATE G12):** Touch-off self-calibration (`≤ 0.5–0.8 A`, `≤ 0.2 rad/s`, commissioning/fault-recovery only), AprilTag fiducial kinematic calibration, locked-idler chirp resonance self-test, `Δ(dθ/dτ)` stiffness trending, power-up deadband/zero-drift checks, IPROPI load-slip monitoring (scoped to heavy `~500 g` payloads; light-object drops are fingertip-sensor events), and automatic dataset episode quarantine on detected slip.

---

## 6. Gripper (`J6`) & Three-Layer Tactile Stack

- **Actuator (`Gp1`, `Gp2`, OPEN GATE G13):** **Backdrivable planetary revolute jaw** with output encoder (hand-movable for LeRobot lead-through calibration; no self-locking worm in the J6 path). Optional power-off retention via spring-closed jaw or jaw brake if task-required.
  - **Sustained squeeze requirement:** `≥ 11.04 N/pad` at the `μ = 0.5` dusty design point (`F = SF · m(g + a) / (2μ)`, `m = 0.5 kg`, `SF = 1.5`, `a = 0.5g`), restated once **G11** measures physical pad-on-crate `μ`.
  - **Fragile modulation band:** `2–3 N/pad` per-finger ceiling (`< 0.25 N/mm²` contact pressure), `≤ 10 mm/s` fragile-probe closure speed.
  - **Verified revolute behaviour:** In whole-task MuJoCo 4.2.0 simulation, the revolute jaw induces a pure gripper y-axis pitch pendulum (`49.1–51.8°` peak rotation, `27.5–30.3 mm` peak slip excursion, `5.9–7.3 mm` endpoint slip) while passing all 5 primary and 4 strict placement criteria.
- **Primary tactile sensor (`Gp3`):** **STMicro `LPS28DFW`** barometric MEMS pads in **Mode 2** (`260–4,060 hPa`, `3,046.75 hPa` headroom above ambient, `200 Hz` ODR, `0.57 Pa` RMS noise → corrected SI NEF **`1.425e-5 N/taxel`**, **`3.19e-5 N/finger`** at `A_eff = 25 mm²`), 5 taxels/finger (10 total) wired `5 × 2` via `SA0` (`0x5C`/`0x5D`) across 5 `TCA9548A` channels, potted in vacuum-cast **Dragon Skin 10 NV** (Shore 10A, `3–4 mm`) pads with per-grasp open-air auto-tare. Elastomer transfer efficiency `α` and contact stiffness `k` are **OPEN GATE G11** bench measurements.
- **Transient tactile complement (`Gp4` + Patch `P-4`):** **TE Connectivity `LDT0-028K`** piezo film (`480 pF` typical, `0.37–0.62 nF` range) per finger driving a **`1 ms` hardware-ISR contact stop**, crack abort, and incipient-slip monitor. The high-Z buffer/comparator and `TCA9548A` mux mount **locally on a wrist/gripper daughter PCB distal to J5** so no raw high-Z piezo leads cross the `320.0°` J5 roll axis alongside `24 V` PWM wiring; J5 crossing uses shielded high-flex silicone/PTFE cable with strain-relieved loops (**G6**).
- **Proprioceptive third vote (`Gp4`):** Motor current (`IPROPI`) + encoder channel for hardware current capping and heavy-payload slip cross-check.
- **Certified simulation separation (`792` trials, `15` cells):** `LPS28DFW` Mode-2 chain achieves `10.69` (cloth–cup), `6.69` (cloth–egg), and `7.78` (cup–egg) Mahalanobis separation. Simulation also flags two G11 calibration hazards: (1) stiff-contact lag overshoot (`13.18 N` true peak on `k ≈ 166 N/mm` cup vs `2.54 N` estimate), and (2) `α` under-read (`α_true = 0.10` vs `α_assumed = 0.35` drives `P(egg fracture) = 1.00`). Both require **G11** physical calibration before crediting the `Gp5` ceiling.

---

## 7. Brakes, Safety, Wiring & Cameras

- **Holding brakes (`B1`, `B2`, OPEN GATE G2):** Spring-applied (strictly non-permanent-magnet), `0 W` hold brakes on `J2/J3`. Coupled opposing hold `5.90 N·m` conservative / `9.69 N·m` backdrive (M3 brake limiting; single-axis `9.8 / 16.2 N·m`).
- **E-stop (`B3`, OPEN GATE G4):** In-stock NC latching E-stop + dual-channel `24 V` force-guided safety relay (`SB115-105-G` is backordered and excluded).
- **ISO/TS 15066 safety case (`B4`, `B5`, OPEN GATE G9):** No energy-threshold claims. Governing conservative rigid-deck screening peak is **`287.60 N`** (`102.7%` of `280 N` blunt transient ceiling; `258.63 N` with Branch A rate taper). Bumper specification: **`A_eff ≥ 1.20 cm²` on chest-reachable edges**, `≥ 0.5–1.0 cm²` elsewhere, zero exposed `0.100"` edges. **`6.2 rad/s` is strictly guarded-cell-only**; collaborative TCP speed cap is derived from G9 compliant data.
- **Harness & Cameras (`W1`, `W2`, `W3`):** Two keyed trunk bundles (`24 V` switched motor bus; shielded `5 V` encoder/home-flag lines). Standard three-camera set (`top` / `front` / `wrist`) with masses included in inertials. The **12° down-tilted front camera mount** frames crate center, all 8 corners, TCP, and target zone across all 7 key task poses (level mount misses crate center at 4 of 7 poses) and is the physics-supported **G6/G14** candidate.
- **Software deliverables (`SW1`–`SW3`, OPEN GATE G7):** LeRobot `Robot` subclass, stock-semantics calibration, LeRobotDataset v3.0 recording, GR00T v3→v2 conversion + `modality.json` (owner and schedule currently **OPEN**), plus acceptance-tested firmware implementing `E2` clamp, `D3` belt-sign lock, `S3/S4` self-tests/quarantine, `Gp5/Gp6` gripper control, and `E5` bus protection.

---

## 8. Clean Bill of Materials Summary

The standalone line-item purchasable Bill of Materials (separating `BENCH-FIRST` / `BUY` lines, `NOT YET FROZEN` gated items, Branch A default vs Branch B/C `ALTERNATE - DO NOT BUY`, and hard `DO-NOT-BUY` bans) is maintained in **[`BOM.md`](BOM.md)**; full vendor/sourcing notes are in [`analysis/supply-chain.md`](analysis/supply-chain.md).

| Subsystem | Verified Baseline Range (USD) | Status / Open Gate |
|---|---:|---|
| Laser-cut `6061-T6` turret plates + bent `5052-H32` channels | `$85–$135` | Unquoted — needs DXF/STEP (**G6**) |
| Primary motors `J1–J3` (×3, encoder/rear-shaft class) | `$138–$257` | SKU & vendor datum freeze (**G3**) |
| Wrist & gripper motors `J4–J6` (×3) | `$90–$150` | SKU + thermal soak freeze (**G13**) |
| Spring-applied brakes `J2/J3` (×2) | `$60–$110` | Unquoted — datasheet + rear-shaft fit (**G2**) |
| Encoders (`AMT21` joint absolute + retained motor-shaft inc.) | `$155–$190+` | J1–J6 SKU & cable freeze (**G10**) |
| `DRV8873HPWPRQ1` drivers + custom 6-ch carrier PCB | `$25–$55+` | PCB fab/SMT unpriced (**G8**) |
| Main controller (`LAUNCHXL-F280049C` / `STM32G474RE` class) | `$26–$74` | RS-485 transceiver unpriced (**G8**) |
| NC latching E-stop + dual-channel 24 V safety relay | `$55–$90` | In-stock substitute table (**G4**) |
| Bearings (`6808-2RS`, `F688-2RS`), belts (`354-3M-6`), seals, fasteners | `$70–$120` | Re-quote on frozen CAD (**G6**) |
| Power & harnessing (`E5` protected 24 V bus + `G15` chopper/TVS/cap bank) | `$45–$75+` | `G15` hardware unpriced (**G15**) |
| Tactile stack (`10× LPS28DFW` + `TCA9548A` + `2× LDT0-028K` + wrist PCB + Dragon Skin) | `~$70–$115+` | Pad build & calibration (**G11**) |
| **Arm-Only Baseline (Exact 11-Row Sum)** | **`≈ $819–$1,371+`** | **Pre-freeze estimate** *(prior rounded headline `$750–$1,255+`)* |
| Station additions (battery `$95–$159`, Jetson Orin Nano `$399`, cameras `≥ $48–$104`, leader `≈ $108`, spares `~$115–$120`, shipping/tax `$60–$100`, unpriced PCB/cables/G15/charger) | `+$660–$820+` | Bottom-up quoted roll-up due at `G2/G3/G4/G8/G13/G15` freeze |
| **Working Station Total** | **`≈ $1,575–$2,245+`** | **"+" is load-bearing for RC2 additions** |

---

## 9. Gates to Build Release (`G1`–`G15`)

| Gate | Scope | Current Status |
|---|---|---|
| **G1** | Baseline simulation certification | **CLOSED-WITH-RIDER** (J4 thermal → G13; crash contract → G9) |
| **G2** | Spring-applied brake SKU, datasheet proof, rear-shaft + encoder stack-up | **OPEN** |
| **G3** | **Motor bench freeze** (decides Branch A vs B vs C; 4-wire Kelvin/Ke/I₀/torque + `45 °C` soak + gearhead shock/backlash) — **blocks CAD, PCB, BOM** | **OPEN (Critical Path #1)** |
| **G4** | In-stock NC latching E-stop + dual-channel safety relay table | **OPEN (Safety Critical)** |
| **G5** | J6 revolute backdrivable gripper architecture decision | **DECIDED** (force-band proof → G13) |
| **G6** | Production CAD (`F3` fold relief, `A_eff ≥ 1.20 cm²` bumpers, open-belt lock, URDF offsets, 12° front-cam mount, J5 cable loops) | **OPEN** |
| **G7** | LeRobot `Robot` subclass, calibration, dataset v3.0, GR00T conversion — named owner & schedule | **OPEN (Critical Path #2)** |
| **G8** | `DRV8873HPWPRQ1` stock capture (`≥ 20 pcs`) + 6-ch carrier PCB fab/SMT quote + `RθJA ≤ 35 °C/W` thermal layout | **OPEN** |
| **G9** | ISO/TS 15066 compliant-proxy assessment (`≥ 1 kHz`) sizing bumper area and collaborative `v_safe` against `287.60 N` | **OPEN** |
| **G10** | Homing/power-loss procedure, keep-alive coverage, `AMT21` stock check, `J1–J6` encoder SKU freeze | **OPEN** |
| **G11** | `LPS28DFW` pad build, `α`/`k`/`μ` bench calibration (`0.05–15 N`), `1 ms` piezo ISR, `≥ 60` egg grasps (`0` fractures → `≲ 5%` @ 95% CI) | **OPEN** |
| **G12** | Self-calibration residuals (`r2`, `r3`), locked-idler Track-A belt endurance & acoustic `T0` / chirp thresholds, injected-slip quarantine | **OPEN** |
| **G13** | `J4–J6` motor/gearhead SKU freeze + `45 °C` thermal soaks + J6 dual force band (`≥ 11.04 N/pad` @ measured `μ` & `2–3 N/pad` egg) | **OPEN** |
| **G14** | Assembly-complete MuJoCo sign-off on frozen G3/G8/G13 parameters + measured G3 gearhead backlash deadband under AMT21 loop (`P-5`) | **OPEN** |
| **G15** | Power bus oscilloscope proof (`V_bus < 33 V` on emergency decel & E-stop drop, `0.4–0.9 V` chopper/TVS separation, `< 5%` hot-swap droop) | **OPEN (Safety Critical)** |
