# TX-101 RC2 — Architecture Decision Records & Eliminated Alternatives

This file records the quantitative root-cause basis for every load-bearing **FINAL RC2** design choice, a compact one-line index of eliminated alternatives, and quantitative rejection cards with explicit re-open triggers.

---

## 1. Dated ADR Index

| ADR-ID | Date | Decision | Supersedes | Status / Open Gates |
|---|---|---|---|---|
| **ADR-001** | 2026-12-20 | Three-belt coaxial `HTD-3M-324` drivetrain (`42:1` / `50.4:1`, open-belt sign locked, `c = 2/3`) | 4-bar linkage drivetrain (Rev 2.0); crossed-belt routing | **FINAL (RC2)** · CAD/offsets in **G6** |
| **ADR-002** | 2026-12-20 | Rigid locked jackscrew / eccentric belt idler + acoustic tension & chirp resonance self-test | Spring-loaded automatic belt idler (RC1) | **FINAL (RC2)** · Endurance & `T0` in **G12** |
| **ADR-003** | 2026-12-20 | `DRV8873HPWPR` (#1 driver) + parallelogram current clamp + protected `24 V ± 5%` regen bus (`28–30 V` chopper, `≥ 4,700 µF`, `SMCJ26A`, downstream E-stop topology) | `DRV8876` (thermal); `DRV8874` as #1; `SMCJ33A` TVS; `1,000 µF` bus | **FINAL (RC2 + P-1/P-2)** · Layout/stock in **G8**; scope proof in **G15**; E-stop SKUs in **G4** |
| **ADR-004** | 2026-12-20 | Motor Branch A (`50.4:1` low-Kv industrial ferrite) default; Branches B (`86.4:1`) & C (`176.4:1`) documented alternatives | `IG-42` at `50.4:1`; `1:49` as default commodity fallback | **FINAL (RC2 + P-3)** · Bench freeze in **G3**; crash compliance in **G9** |
| **ADR-005** | 2026-12-20 | `LPS28DFW` (Mode 2, `5 × 2` SA0 mux, Dragon Skin 10 NV) + wrist-local `LDT0-028K` piezo (`1 ms` ISR) + IPROPI tactile stack | `LPS22HB` primary (RC1); `LPS25HB`; `DIGIT`; `ReSkin`/`AnySkin` primary; `FSR-402` primary | **FINAL (RC2 + P-4)** · `α`/`k`/`μ` & `≥ 60` egg grasps in **G11** |
| **ADR-006** | 2026-12-20 *(amended 2026-12-29)* | First-article `J6` default: **`Tr8×8` opposed parallel jaw (`stock 22 mm G11-FTO`, `0.60–84.60 mm` stroke, `10.7 N/jaw`)** + joint-side `AMT21` absolute encoders (`AMT212D-V` / `A-V` in-stock swaps) with retained `J1–J3` motor-shaft incremental encoders *(revolute planetary jaw retained as documented fallback)* | Self-locking worm J6; incremental-only joint sensing (`AMT102-V`) | **FINAL (RC2 + Sprint 20)** · J6 soak in **G13**; encoders in **G10**; backlash deadband in **G14** |
| **ADR-007** | 2026-12-31 | **US / Zero-REE Staged Drive Path & Stage-2 Aesthetic Packaging (`Concept C-Rev2.6`):** Retain `GO_STAGE1_BENCH_ONLY` on founder **`HOLD`** (`SWB-03` + `BDPG-60-110-R15` + `HTD-3M`, zero spend); promote **Concept C-Rev2.6 (Pre-Metal Single-Manifold ISO-13857 Circular-Saucer Hybrid — `93/93` single-manifold solids, `20,423/20,423` B-Rep `0.0000 mm³`, capped `≤Ø20 mm` umbilical dome lid, turret-deck-anchored idlers inside rim-flush tapered base guards w/ `0.0000 mm³` exposed lid slot, cheek-walled elbow guard, anchored `J4` bevel drum guard, outboard `+Y` guarded `J6` 3-gear bay w/ unobstructed `86.4 ≥ 84.6 mm` stroke, `72 mm` M4 split-clamp straps, conformal `-X` fan shroud, `J1` `18T→66T`, stock `9/15 mm` `3MGT`, output `AMT21` encoders, 3D-eigenvalue `H3` & coaxial slip observer)** verified by unanimous Round-6 blind 3-seat sign-off (`docs/concept_c_rev2_panel_audit.md`) | Rectangular `220 mm` tucked-turret box; `402 mm` outward motor ears; Concept C v1 inline-link ferrite motors; Chinese rare-earth NdFeB QDDs | **SIGNED OFF PRE-METAL (`SIM_SCREENING_ONLY`, Round-6 `3/3 PASS`, `0 P0, 0 P1`)** · G6 detail drawings & physical **G2–G15** `OPEN` |

---

## 2. Load-Bearing Final Decisions (Root-Cause Engineering Record)

### ADR-001 — Three-Belt Coaxial Drivetrain Over 4-Bar Linkage
- **Root Cause:** In a parallelogram 4-bar linkage, transmission angle varies `1:1` with elbow angle. Keeping transmission angle within the usable `25°–155°` band yields at most **`130°`** of elbow span — whereas SO-101 kinematic compatibility mandates **`194°` (`±97°`)**. Even at a reduced `±78°` claim, the transmission angle collapses to **`12°`**, and a branch-flip singularity sits at **`q3 ≈ ±90°`** directly inside the required range.
- **RC2 Solution:** Three enclosed coaxial `HTD-3M-324` timing belts (`J1`: `N_J1 = 3.0 · N_plan = 42:1`, `J2/J3`: `N_total = 3.6 · N_plan = 50.4:1` at `N_plan = 14`, coupling `c = 48T/72T = 2/3`) deliver exact constant leverage across the full `±97°` elbow range with zero singularities. Open-belt routing is locked in CAD and firmware because crossed routing imposes **`2.54×` M2 current** and **`6.47×` M2 copper loss**.

### ADR-002 — Rigid Locked Jackscrew / Eccentric Idler Over Spring-Loaded Automatic Idler
- **Root Cause:** Automotive/conveyor spring tensioners rely on a unidirectional drive with a permanent slack span. TX-101's coaxial `HTD-3M` drives are bidirectional and reversing; at torque caps (`6.5–7.67 N·m`), tight-side differential pulls reach **`189–223 N`** on J2 (`72T`, `r = 34.38 mm`) and **`378–446 N`** on J3 inner (`36T`, `r = 17.19 mm`). Half the reversals place any single-span passive spring idler directly on the tight span, collapsing the spring, unloading the opposing span (`→ 0 N` when pretension `T0 < ΔT/2`), and causing belt ratcheting. Dual-opposed springs introduce series compliance on every reversal, and any compliant boundary destroys the acoustic chirp resonance self-test (`f₁ = (1/2L) · √(T/λ)`).
- **RC2 Solution:** Rigid locked jackscrew/eccentric idler tensioned to a logged acoustic-frequency target at assembly with a `24–48 h` run-in check. Belt health is tracked continuously via `Δ(dθ/dτ)` stiffness trending and parked-pose chirp resonance against Track-A endurance thresholds (**G12**).

### ADR-003 — `DRV8873HPWPR` #1 Driver & Protected `24 V ± 5%` Regenerative Bus
- **Root Cause (Thermal):** At sustained `3.00 A` clamp current in `55 °C` ambient air, `DRV8874` (`200 mΩ`) reaches **`Tj = 152.2 °C`** (above both the `125 °C` design ceiling and `150 °C` operating max), and `DRV8876` reaches **`204 °C`** at `1.85 A / 45 °C`. By contrast, **`DRV8873HPWPR`** (`150 mΩ`, `10 A` peak, `RθJA = 27.8 °C/W` per TI SLVSET1) runs at **`Tj = 111.3 °C`** under sustained `3.00 A / 55 °C` — clearing the `125 °C` ceiling by `13.7 °C`.
- **Root Cause (Regen Overvoltage & E-Stop):** During emergency deceleration, `0.86 J` of regenerative energy dumped into a `1,000 µF` bus drives `V_peak = √(24² + 2·0.86/0.001) = 47.9 V` — breaching the drivers' **`40 V` absolute maximum** (`37/38 V` operating maxima). A `33 V` standoff TVS (`SMCJ33A`) has `VBR = 36.7–40.6 V` and clamps at `53.3 V @ 28.2 A`, providing zero protection below driver destruction.
- **RC2 Solution (`E5` + `P-1` + `P-2`):** Regulated `24 V ± 5%` (`≤ 25.2 V`) `≥ 15 A` boost stage + active **`28–30 V`** MOSFET brake-chopper shunt (`28.0–28.5 V` turn-on, holding `V_bus < 33 V`) + **`≥ 4,700 µF`** bulk capacitance (bounds `1.45 J` to `34.5 V` alone) + **`SMCJ26A`** fast-transient backup (`VBR = 28.9–31.9 V`, credited only `< 15 A`), ALL mounted **downstream of the E-stop power-cut relay**, paired with a dedicated force-guided relay pole directly breaking the `24 V` spring-brake coil rail (fast-decay Zener/TVS flyback) and asserting `nSLEEP/DISABLE`. Closed by oscilloscope proof (**G15**).

### ADR-004 — Motor Branch A (`50.4:1`) Default Over Branches B (`86.4:1`) & C (`176.4:1`)
- **Root Cause:** Whole-task simulation (`H1`) passes on all three branches (`μ = 1.2` and `μ = 0.5`), but ISO/TS 15066 rigid-deck crash screening at `6.2 rad/s` (`280 N` blunt transient ceiling) cleanly separates them via reflected armature inertia (`N²` scaling):
  - **Branch A (`50.4:1`, `1.00×` inertia = `0.018 kg·m²`):** `244.33 N` coast / **`258.63 N`** driven (with `5.41 rad/s` rate taper; `287.60 N` legacy no-taper figure retained conservatively for bumper sizing `A_eff ≥ 1.20 cm²`) → **PASS**.
  - **Branch B (`IG-42 1:24`, `86.4:1`, `2.94×` inertia):** `275.99 N` coast / **`317.37 N` driven → FAIL**, plus `0.89×` uncoupled static margin and `I₀ ≤ 0.452 A` marginality on `T1 ≥ 6.0 N·m` (`P-3`), with IG-42 vendor data unverified pending G3.
  - **Branch C (`IG-42 1:49`, `176.4:1`, `12.25×` inertia):** **`389.05 N` coast / `352.11 N` driven → FAIL both**, and rated slew `3.55 rad/s` fails the `4.7 rad/s` SO-101 reference.
- **RC2 Solution:** Branch A is default `#1` on every physics-measurable axis; Branches B and C remain documented alternatives until physical **G3** bench data freezes the SKU.

### ADR-005 — `LPS28DFW` (Mode 2) + Wrist-Local `LDT0-028K` Piezo + IPROPI Tactile Stack
- **Root Cause:** The earlier `LPS22HB` (`1,260 hPa` rail) leaves only **`246.75 hPa` (`0.0247 N/mm²`)** headroom above ambient — **`10.1×` below** TX-101's `0.25 N/mm²` egg pressure limit, saturating on any localized contact at elastomer transfer `α ≳ 0.10`.
- **RC2 Solution:** **`LPS28DFW` in Mode 2** (`260–4,060 hPa`) delivers **`3,046.75 hPa` headroom (`12.35×` higher)** at `200 Hz` ODR and `0.57 Pa` RMS noise (SI NEF `1.425e-5 N/taxel`, `3.19e-5 N/finger` across 5 taxels/finger), wired `5 × 2` via `SA0` (`0x5C`/`0x5D`) over 5 `TCA9548A` channels in Dragon Skin 10 NV pads. Complemented by per-finger **`LDT0-028K`** piezo film (`480 pF`, `1 ms` hardware-ISR stop) conditioned on a **local wrist/gripper daughter PCB distal to J5** (`P-4`, keeping high-Z leads off the `320.0°` J5 PWM crossing) and `IPROPI`/encoder heavy-load cross-check. Verified Mahalanobis separation across `792` simulated trials: `10.69` (cloth–cup), `6.69` (cloth–egg), `7.78` (cup–egg). Physical `α`, `k`, `μ`, and `≥ 60` egg grasps close in **G11**.

### ADR-006 — First-Article `Tr8×8` Parallel Jaw (`J6`) & Dual-Encoder Sensing (`AMT21` + Motor Incremental)

- **Sprint 20 Amendment (2026-12-29, resolves revolute-vs-parallel conflict):** First-article builds standardize on the **`Tr8×8` opposed parallel jaw (`stock 22 mm G11-FTO` pads, `0.60–84.60 mm` stroke, `10.7 N/jaw`)** proven across **`87/106` (`82.1%`)** HF zero-weld tasks (`83/83` rigid/articulated) and **`22/22` (`100%`)** Wegiel Royal 30 `±1.5 mm` pocket-offset self-centering (`0.00 mm` neighbor shift vs SO-101 hinged arc `0/15`). The RC2 backdrivable planetary revolute jaw remains documented as a fallback if physical **G13** testing reveals unexpected `Tr8×8` drag or wear.
- **Root Cause:** Self-locking worm drives cannot be hand-moved for LeRobot lead-through calibration, and the previously listed `150:1` `28 mm` worm gearmotor does not exist as an orderable SKU. On sensing, incremental-only joint encoders (`AMT102-V`) lose joint state on every power cycle or hot-swap, whereas absolute-only joint encoders cannot feed `E3` hardware quadrature counters or `S3` belt-slip residuals.
- **RC2 Solution:** Backdrivable planetary revolute jaw with output encoder meeting `≥ 11.04 N/pad` sustained (`μ = 0.5` design point) and `2–3 N/pad` egg modulation (**G13**), paired with joint-side `AMT21` RS-485 absolute encoders as position truth (`S5`) and retained `J1–J3` motor-shaft incremental encoders feeding exact decoupled slip residuals `r2` and `r3 = q3_abs − (θ_m3/N3 − (2/3)·q2_abs)` (**G10 / G12**). Gearhead backlash is modelled as an in-loop deadband under the joint-side AMT21 control law (**P-5 / G14**).

---

## 3. Eliminated Alternatives (One Line Each)

- **Rev 2.0 4-bar drivetrain:** Eliminated because a parallelogram 4-bar caps clean transmission angle (`25°–155°`) at `130°` vs `194°` (`±97°`) required, collapses to `12°` at `±78°`, and hits a branch-flip singularity at `q3 ≈ ±90°`.
- **Capstan drive as primary (`1/16"` steel / Dyneema):** Eliminated as primary because cyclic cable fatigue yields a `~1–8 week` consumable replacement interval (retained only as a bench-backup consumable `D7`, `SF = 7.53×`, `D/d = 28.9`).
- **Spring-loaded automatic belt idler:** Eliminated because bidirectional reversing drives have no permanent slack span, collapsing under `189–446 N` tight-side pulls and corrupting the rigid-boundary chirp tension self-test.
- **`DRV8874` / `DRV8243` as #1 driver (and `DRV8876` / SPI `DRV8243SQDGQRQ1` banned):** Eliminated from #1 because `DRV8874` hits `Tj = 152.2 °C` at `3.00 A / 55 °C` (`> 150 °C` max; `DRV8876` hits `204 °C` at `1.85 A / 45 °C`), vs `111.3 °C` for `DRV8873HPWPR`.
- **`LPS22HB` (and `LPS25HB`) barometric tactile:** Eliminated because `LPS22HB`'s `1,260 hPa` rail leaves only `0.0247 N/mm²` headroom (`10.1×` below the `0.25 N/mm²` egg limit), and `LPS25HB` caps at `25 Hz` ODR.
- **`DIGIT` / optical tactile (`GelSight`):** Eliminated due to `$710/gripper` commercial cost (`10–20×` barometric), skilled 3-stage gel casting, indirect ML-inferred force, per-finger USB/compute overhead, and archived upstream repos.
- **`ReSkin` / `AnySkin` magnetic skin as primary:** Eliminated as primary because force is ML-inferred without a datasheet floor and suffers unmitigated magnetic stray-field interference millimetres from the PWM gripper motor (`$256/gripper` ready-made).
- **`FSR-402` film as primary force sensor:** Eliminated because `+10%` hysteresis, `~5%/decade` creep under held load, and `±6–25%` part-to-part spread match or exceed the entire `±0.5 N` egg safety margin.
- **Slide jaw & self-locking worm `J6`:** Eliminated because the specified `150:1` `28 mm` worm SKU does not exist (orderable `150:1` is a non-self-locking `37 mm` spur unit) and a self-locking drive breaks hand-movable LeRobot calibration; revolute planetary jaw (`G5`) governs.
- **Motor Branches B (`86.4:1`) & C (`176.4:1`) as defaults (and `IG-42` at `50.4:1`):** Eliminated as defaults because `IG-42` at `50.4:1` delivers only `0.51×` static load (`1.79 N·m` vs `3.55 N·m`), Branch B fails `6.2 rad/s` driven crash screening (`317.37 N > 280 N`), and Branch C fails both crash cases (`389.05 / 352.11 N`) and slew (`3.55 < 4.7 rad/s`).
- **Concept C v1 inline-link US ferrite motors (`L1=140 / L2=155 mm`):** Eliminated by blind 3-seat expert panel (`0/3 FAIL`, `docs/concept_c_panel_audit.md`) due to axial length deadlock (`160–170 mm > 140 mm`), `12/43` static B-Rep clashes + articulated ROM collisions (`J3 @ 62°`, `J4 @ 46°`), `11×–22×` output-shaft `G2` brake shortfall, `J2` cold overload (`6.62 > 5.90 N·m`) + ferrite/PETG thermal runaway, and `-54.23 mm` unloaded (`0 g`) forward tip-over.
- **Rare-earth NdFeB QDD / Harmonic / Cycloidal as Stage-2 default:** Eliminated for PC-range personal robot BOM because China controls `>85%` of sintered NdFeB processing while US-made DFARS QDDs (`$879–$4,500/joint`), harmonics (`$950/joint`), and cycloidals (`$1,100/joint`) break PC-range pricing by `3×–10×` (`docs/us_sourced_drives_trade_study.md`).

---

## 4. Quantitative Rejection Cards (Top 5 Tempting Forks & Re-open Triggers)

### Fork 1 — 4-Bar Linkage Drivetrain
- **Eliminated metric:** Max clean transmission band (`25°–155°`) = `130°` vs `194°` (`±97°`) SO-101 mandate; `12°` transmission angle at `±78°`; branch-flip singularity at `q3 ≈ ±90°`.
- **RC2 replacement:** Three-belt coaxial `HTD-3M-324` (`50.4:1`, constant leverage across full `±97°`).
- **Re-open trigger:** Only if the programme formally drops SO-101 elbow-range compatibility (`±97° → ≤ ±60°`) **or** adopts a geared 5-bar architecture with a full published CAD/kinematic proof passing all `H1–H4` criteria.

### Fork 2 — Spring-Loaded Automatic Belt Idler
- **Eliminated metric:** Reversing tight-side differential pulls of `189–223 N` (J2) and `378–446 N` (J3 inner) place a single-span spring idler in the tight span on `50%` of reversals, collapsing pretension (`T_slack → 0 N`) and invalidating chirp resonance `f₁ = (1/2L)√(T/λ)`.
- **RC2 replacement:** Rigid locked jackscrew/eccentric idler (`F2/S4`) with logged acoustic assembly tension and `24–48 h` run-in check.
- **Re-open trigger:** Only if **G12** Track-A endurance proves belt creep requires manual re-tensioning more frequently than the operational PM interval **and** a non-compliant ratcheting/one-way mechanical take-up (never a passive spring) passes bidirectional `446 N` peak-load testing without corrupting stiffness diagnostics.

### Fork 3 — RC1 Driver / TVS / Bus Stack (`DRV8874` + `SMCJ33A` + `1,000 µF`)
- **Eliminated metric:** `DRV8874` reaches `Tj = 152.2 °C` at `3.00 A / 55 °C` (`> 150 °C` abs max); `0.86 J` regen into `1,000 µF` spikes bus to `47.9 V` (`> 40 V` driver abs max) while `SMCJ33A` (`VC = 53.3 V`) never clamps in time.
- **RC2 replacement:** `DRV8873HPWPR` (`Tj = 111.3 °C` at `27.8 °C/W`) + `28–30 V` active MOSFET brake-chopper + `≥ 4,700 µF` bank + `SMCJ26A` downstream of E-stop relay.
- **Re-open trigger:** `DRV8874PWPR` may re-open as #2 **only** if **G8** stock capture shows `DRV8873HPWPR` unavailable (`< 20 pcs`) **and** firmware hard-derates sustained continuous current below `2.2 A` (preserving `Tj ≤ 125 °C` at `55 °C`); `SMCJ33A` and `1,000 µF` cannot re-open on any `40 V`-rated driver.

### Fork 4 — Slide Jaw / Self-Locking Worm `J6`
- **Eliminated metric:** Specified `28 mm` `150:1` worm SKU does not exist (closest orderable part is Pololu `#4697`, a `37 mm` non-self-locking spur unit at `$60.95`); self-locking jaws prohibit manual lead-through calibration.
- **RC2 replacement:** Backdrivable planetary revolute jaw with output encoder (`G5/Gp1`, passing `H1` at both `μ = 1.2` and `μ = 0.5`).
- **Re-open trigger:** Slide jaw may re-open **only** if **G14** / physical **G11** testing shows the revolute jaw's verified `49–52°` pitch-pendulum swing causes unacceptable task failures on target customer objects that cannot be resolved by pad geometry or grasp-pose planning.

### Fork 5 — Motor Branches B (`IG-42 1:24`, `86.4:1`) & C (`IG-42 1:49`, `176.4:1`) as Default
- **Eliminated metric:** Branch B fails `6.2 rad/s` driven crash screening (`317.37 N > 280 N`), has `0.89×` uncoupled static margin, and requires `I₀ ≤ 0.452 A` to clear `T1 ≥ 6.0 N·m` (`P-3`); Branch C fails both crash screens (`389.05 / 352.11 N`) and slew (`3.55 < 4.7 rad/s`) at `12.25×` reflected inertia.
- **RC2 replacement:** Branch A (`50.4:1` low-Kv industrial ferrite, `258.63 N` driven PASS, `1.00×` inertia).
- **Re-open trigger:** Branch B may be promoted at **G3** **only** if (i) no orderable Branch A low-Kv ferrite motor passes G3 at acceptable unit cost, (ii) G3 bench measurements confirm `I₀ ≤ 0.452 A` and `< 105 °C` coupled soak, **and** (iii) **G9** compliant ISO/TS 15066 testing + speed-cap policy formally approves a reduced guarded/collaborative speed envelope accepting the `317.37 N` rigid-deck screening margin.

### Fork 6 — Concept C v1 Inline-Link US Ferrite Motors (`L1=140 / L2=155 mm`)
- **Eliminated metric:** Blind 3-seat expert panel `0/3 FAIL` (`docs/concept_c_panel_audit.md`): `3.91 kg` mass (`+2.16 kg` distal motors), `12/43` static B-Rep clashes (`160–170 mm` stack > `140 mm`), `J3` collision at `62°` & `J4` at `46°`, `Ø39 mm` output-shaft `G2` brake Maxwell limit `≤ 1.04 N·m` vs `6.62 N·m` (`11×–22×` short), `J2` static `6.617 > 5.90 N·m` continuous (`74.5%` combined η) causing `~31 W` stall thermal runaway, and `-54.23 mm` unloaded (`0 g`) tip-over.
- **Replacement:** Stage-1 `GO_STAGE1_BENCH_ONLY` (`SWB-03` + `HTD-3M`, on founder `HOLD`) unchanged; Stage-2 pivots to **Concept C-Rev2.6 (Sculpted Circular-Dome Coaxial-Belt Hybrid)** keeping motors + rear-shaft `SWB-01` brakes in a vented circular aluminum base dome while retaining Concept C's slim tapered clamshell link aesthetic.
- **Re-open trigger:** Inline/puck joint-mounted drives may re-open in **Stage-3** **only** if rare-earth-free US ferrite axial-flux pancake motors (e.g., `Conifer Motion CTM`) + US 1–2 stage planetaries (`Carson Mfg` / `CGI Inc.`) reach `< $180/joint` retail availability at `< 0.55 kg/joint` and pass full articulated all-pairs B-Rep, thermal soak, and `H3` screening.
