# TX-101 Offline Browser Engineering Tools

All tools in this directory are **100% self-contained single-file HTML5 utilities** (`Apache-2.0`, `zk0.bot`):
- **Zero external URLs / CDNs** — open directly via `file://` with no internet connection and no build step.
- **Zero telemetry** — all math, audio FFT processing, and CSV/JSON exports stay inside your browser.

| Tool | Purpose | Key Output |
|---|---|---|
| [`belt-tuner/index.html`](belt-tuner/index.html) | WebAudio FFT acoustic pluck tuner for `HTD-3M-324` (`116 mm` centers, `T = 4 L² λ f₁²`) | Live `f₁` (Hz), belt tension (N), `0 / 24 / 48 h` run-in CSV log |
| [`reach-inspector/index.html`](reach-inspector/index.html) | Interactive 3-DOF planar IK (`RC2 +95°` vs. `G6 +120°`), `G12` keep-out overlay, `E2` `3 A` parallelogram & `DRV8873HPWPR` `Tj` / `G8` `RθJA` headroom | Live reachability, torque-clamp margins, thermal pass/warn |
| [`tactile-cal/index.html`](tactile-cal/index.html) | Dead-weight calibration curve-fitter (`G11-FTO` foil strain-gauge default, thick-film FSR power-law, `EXP` potted-baro w/ `G0-IP` watch), pad stiffness `k`, clean/dusty friction `μ` & squeeze check | `SoftCloseStateMachine`-compatible `calibration.json` & `bench_log.csv` |
| [`chopper-calc/index.html`](chopper-calc/index.html) | `G15` active brake-chopper & `E96` divider tolerance calculator (`V_ref`, `R_top/R_bot/R_hyst`, `C_bus`, `E_regen`, `R_dump`), `SMCJ26A` knee margin & `0–80 ms` (`dt=10 µs`) ODE canvas | Pass/fail corners, `V_bus(t)/I_chop(t)/I_TVS(t)` plot, hot-swap droop & JSON copy |
| [`brake-power-calc/index.html`](brake-power-calc/index.html) | `G4`/`B3` spring-brake exact `RL` fast-decay flyback (`0.7 V` bare diode vs `24.7/33.7/36.7 V` TVS+D) & `B6` `129.6 Wh` station runtime / PWM economizer calculator | `i(t)` decay curve, `t₀`/free-fall/coast, stacked power bar (`3.7–5.2 h` band) & Copy JSON |
| [`pcb-tactile-calc/index.html`](pcb-tactile-calc/index.html) | `G8` 6-ch `DRV8873HPWPR` carrier PCB thermal/via-farm solver (TI `SLVSET1`-calibrated annular fin) & `G11-FTO` foil strain-gauge bridge / `LDT0-028K` `ISR_N` signal-chain calculator | `RθJA(A)` curve vs `35.0 °C/W` & conv. floor, `v_out(t)` piezo transient, CMOS/BJT & Copy JSON |
| [`rev211-bom-explorer/index.html`](rev211-bom-explorer/index.html) | Stage-2 `Concept C-Rev2.11` (`161.3/182.0 mm`) interactive `99/99`-part OpenCASCADE BOM & `C-Rev2.10` diff, `34/34` CNC billet buy-to-fly migration simulator, `4` nested laser sheets, `3/3` ISO 13050 belts & `G6` hardware kitting checklist (`46` COTS + `19` bins) | Live filter/CSV export, waste-migration toggle (`93.6%` of naive waste in 8 shells → `-91.7%` net savings at `1.3×` BTF), offline kitting checklist |
| [`rev211-coax-inspector/index.html`](rev211-coax-inspector/index.html) | Stage-2 `Concept C-Rev2.11` vs `C-Rev2.10` dual-canvas coupled coaxial torque (`c=24/44`), `Ø272 mm` saucer & `Wegiel Royal 30` (`64/64` vs `52/64`) reach overlay, `J1` cubic SLS slew slider & 6-pose ISO/TS 15066 `H3` comparator | Live serial vs coupled `J2/J3/J4` hot `65 °C` margins, `1.10 s` / `2.80 s` slew caps, primary MuJoCo `4.2.0` JSON copy |

> **Screening Disclaimer:** Sample/preset numbers inside these tools are synthetic preview values for verifying UI formulas. Replace them with real bench measurements before closing **`G2`**, **`G4`**, **`G8`**, **`G9`**, **`G11`**, **`G12`**, **`G13`**, or **`G15`**.
