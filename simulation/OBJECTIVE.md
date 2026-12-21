# TX-101 RC2 — Physics-True Test Record: Objective & Decision Rules

Written 2026-12-20, BEFORE any RC2-parameterized run. Founder instruction
(2026-12-20 13:51 CT): "Keep testing together and arrive at a physics true
design that is optimal for our goal." This file states what "optimal" means
for this test campaign, what is a hard constraint vs an optimization axis,
and which decisions physics is NOT authorized to make. Any weighting that
trades a hard constraint against an axis is a founder call — flagged in the
report, never decided silently here.

## The goal the design is optimized for

An SO-101-compatible station for the zk0 federated-learning factory:
LeRobot/SO-101 dataset and slew compatibility, certified whole-task
pick-and-place, the ISO/TS 15066 safety case, and — once the hard
constraints hold — station cost and runtime as the optimization axes
(RC2 §(b) $1–$3, SW1–SW2).

## Hard constraints (a branch that fails one is not "cheaper", it is out)

- **H1 — Whole-task PASS, assembly-complete, both friction worlds.** The
  five verified criteria (zone, jaw open at end, clean disengagement,
  contact-free tail, no undo) PLUS the assembly verifier's stricter
  variants (whole-rotated-crate corner margin; disengagement with zero
  grace window; no-undo from the open-start anchor; tail contact force =
  crate weight only) — at the design point μ = 1.2 AND at dusty μ = 0.5
  (G14). μ values are effective pair coefficients measured in-sim by a
  drag calibration, not geom values assumed to combine a particular way.
- **H2 — Slew compatibility.** The branch must execute the SO-101-class
  in-range motion: reference peak joint rate 4.80 rad/s (the fastest
  in-range triangular swing at the 6.0 rad/s² accel cap, T3 record) and
  the 4.7 rad/s @ 12 V SO-101 comparison figure (RC2 SW2). Rated slew
  below 4.7 rad/s, or a no-load cap below 4.80 rad/s, fails H2.
- **H3 — Brake holds + 15066 screening.** Brake hold is static and
  motor-off, hence branch-independent: the certified T4 record (coupled
  5.90 N·m conservative, sag < 1°) stands for all branches and is cited,
  not re-run. The 15066 screening case IS branch-dependent through
  reflected inertia: T5 driven/coast crash spot re-runs per branch,
  reported against the 280 N blunt transient ceiling as a conservative
  rigid-deck screening (not an Annex A measurement — G9 decides).
- **H4 — Clamp & thermal limits.** Motor-space coupled parallelogram
  clamp at I_lim = 3.00 A (RC2 E2: |τ3| ≤ T1 AND |τ2 − (2/3)τ3| ≤ T1,
  T1 = N_total·η·Kt·I_lim) enforced in the controller; unclamped demand
  peaks logged against the DRV8873HPWPR 10 A hardware peak (TI SLVSET1).
  Driver thermal: steady-state-equivalent junction trace
  Tj = 55 °C + I²·RDS,hot·27.8 °C/W (RDS,hot = 1.5 × 150 mΩ; RθJA per TI
  SLVSET1 §6.4) must stay ≤ 125 °C design ceiling (electrical verification record D4
  criterion). Motor thermal: task RMS current ≤ branch continuous
  current implied by its continuous torque rating.

## Optimization axes (ranked only within branches that pass H1–H4)

No numerical weighting between axes is set here — none exists in the
record, and inventing one is a founder call. The report ranks branches
per axis and states the Pareto picture:

- **A1 — Reflected inertia / backdrivability** (J_ref ratio, assumption-
  free N² scaling from the model's 0.018 kg·m² @ 50.4:1 baseline; absolute
  J_ref inherits the record's unsourced J_r — flagged, ratios exact).
- **A2 — Thermal margin** (driver Tj headroom to 125 °C; motor
  I_rms/I_cont; copper-loss I²t per task).
- **A3 — Runtime direction** (per-task electrical energy of J2/J3 drive;
  the station runtime re-baseline itself is owed at the G2/G3/G13/G15
  freeze — RC2 C-5 — and is NOT re-published from these runs).
- **A4 — Station cost direction** (branch motor cost only as recorded in
  the panel record; no new prices invented).

## Branch parameter sets (provenance per figure in the builder notes)

| | A: low-Kv @ 50.4:1 (#1) | B: IG-42 1:24 @ 86.4:1 (#2) | C: IG-42 1:49 @ 176.4:1 (#3) |
|---|---|---|---|
| N_plan / N_total / N_J1 | 14 / 50.4 / 42 | 24 / 86.4 / 72 | 49 / 176.4 / 147 |
| Kt (N·m/A) | 0.065 (record) | 0.03494 † | 0.03494 † |
| η | 0.78 | 0.78 | 0.78 |
| τ_cont joint (N·m) | 4.72 (record) | 3.153 † | 4.98 ‡ |
| Rated slew (rad/s) | 4.69 (bracket low) | 6.98 † | 3.55 † |
| Rate cap (rad/s) | 5.41 (bracket high) | 8.48 † (733 rad/s motor ÷ N) | 4.16 † |
| Armature J2/J3 (kg·m²) | 0.018 (1.00×) | 0.0529 (2.94×) | 0.2205 (12.25×) |
| T1 clamp @ 3.00 A (N·m) | 7.67 | 7.06 | 14.42 |

† external review input, UNVERIFIABLE from primary sources (electrical verification record D2) —
conditional on the G3 vendor datum set. ‡ SuperDroid distributor figure
(15 kg·cm); external review's input gives 5.31 N·m — G3 decides.

## Grip law under test (RC2 Gp1/Gp6, both μ worlds)

Force-regulated squeeze, target per pad F(μ) = SF·m·(g+a)/(2μ) with
SF = 1.5, a = 0.5 g, m = 0.5 kg (RC2 C-8): **4.60 N/pad at μ = 1.2;
11.04 N/pad at μ = 0.5.** Feedback in the task sim is true pad contact
force (disclosed simplification; the sensor-in-loop law is the tactile
battery's subject). The legacy position-grip run on the unmodified
assembly model is the regression anchor and runs first.

## What physics cannot decide (stays OPEN, bench named — never sim-passed)

- Motor freeze (G3): R_m, true Kt/Ke, I₀, stall, gearhead shock/backlash
  for every branch; the speed–torque transient (needs R_m).
- α (pad stress transfer) and k (contact stiffness) values (G11 bench
  calibration): sim sweeps them and reports sensitivity, incl. the
  α-calibration-error case (α_assumed = 0.35 fixed, α_true swept).
- True dusty μ of the physical pad/crate pair (G11 bench friction test):
  sim uses μ = 0.5 as the interim design point per RC2 C-8.
- J6 stiction/backlash magnitudes (G13): sim Monte-Carlo over labelled
  swept values only.
- Egg pressure criterion under a compliant pad (G11): rigid-pad Hertz
  estimate in sim is a screening number, as in the verified record.
- ISO/TS 15066 compliance itself (G9): sim gives screening inputs only.
- Regen/bus behaviour (G15): oscilloscope proof, not modelled here.

## Addendum (2026-12-20, founder catch 13:57 CT) — belt architecture fidelity

The design has THREE belts: the J1 turret belt (D1), the J2 coaxial belt
(72T, pitch radius 34.38 mm), and the J3 inner coaxial belt (36T, pitch
radius 17.19 mm); c = 48T/72T = 2/3 is a belt ratio between stages. The
dynamics model remains the exact joint-space coupling law, but every run
additionally reports PER-STAGE differential span tension
ΔT = |τ_stage| / r_pulley, checked against the record's cap bands
(J2 189–223 N; J3 378–446 N, both = ΔT at τ ∈ [6.5, 7.67] N·m). Absolute
tight-side tension requires the assembly pretension T0, which RC2 sets by
a logged acoustic target at assembly (S4) and does not numerically
specify — it stays an assembly/G12 item, as do belt elastic stretch and
the J3 inner-belt rupture case (G12). The J1 stage reports torque only;
its pulley radius is a G6 CAD item and is not invented here. A corrected
x-ray render from the RC2 model (three distinct labelled belts, locked
jackscrew idler, DRV8873-labelled board) is a campaign deliverable, and
PHYSICS_TRUE_REPORT.md carries a visual-fidelity note on the earlier
one-belt cut.

## Method fences

- Builder ≠ verifier: a separate context re-runs the decisive sims from
  the model files and recomputes headline figures before anything is
  called certified.
- Every number in the report carries source · field · timestamp.
- No underived constants: new numbers cite derivation or datasheet.
- The belt path is modelled rigid — consistent with RC2's locked
  jackscrew idler (C-1); no spring compliance is introduced anywhere.
