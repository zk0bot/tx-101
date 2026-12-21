# TX-101 RC2 — PHYSICS-TRUE REPORT

**Date:** 2026-12-20. **Instruction:** founder, 2026-12-20 13:51 CT —
"Keep testing together and arrive at a physics true design that is optimal
for our goal." **Method:** RC2-parameterized MuJoCo 4.2.0 campaign
(`./`), builder seat and independent verifier seat in separate
independent verification contexts (builder ≠ verifier). External RC2 concurrence folded
in via the verified PATCH ADDENDUM (below).

**Overall verdict: the RC2 physics campaign is CERTIFIED-WITH-CORRECTIONS
by the independent verifier (`SIM_VERIFICATION.md`); the
corrected x-ray render is CERTIFIED by a fresh re-verification context
(`RENDER_REVERIFICATION.md`). Physics confirms RC2's design
choices and branch order — no RC3 section is warranted (see §7). RC2
remains a DESIGN release candidate: the bench gates named in §6 still
freeze the build, G3 first.**

---

## 1. Objective (written before any run — `OBJECTIVE.md`)

The design is optimized for an SO-101-compatible station for the zk0
federated-learning factory: LeRobot/SO-101 dataset and slew compatibility,
certified whole-task pick-and-place, the ISO/TS 15066 safety case, and —
once the hard constraints hold — station cost and runtime.

**Hard constraints.** H1 whole-task PASS (5 verified criteria + 4 strict
variants) at μ = 1.2 AND dusty μ = 0.5. H2 slew compatibility (in-range
peak 4.80 rad/s; 4.7 rad/s @ 12 V SO-101 figure). H3 brake holds (certified
T4 record, branch-independent) + 15066 screening per branch vs the 280 N
blunt transient ceiling. H4 RC2 parallelogram clamp at I_lim = 3.00 A,
DRV8873HPWPR 10 A peak, Tj ≤ 125 °C at 55 °C ambient, motor RMS ≤ branch
continuous.

**Optimization axes** (no weighting set — none exists in the record):
A1 reflected inertia / backdrivability, A2 thermal margin, A3 runtime
direction, A4 station cost direction. **Any weighting that trades a hard
constraint against an axis is a founder call** — flagged in §8, not
decided here.

## 2. Whole-task results — all branches pass H1 in both friction worlds

Regression anchor first: the unmodified legacy assembly exam re-run
reproduces the certified record within 0.03% (offset 14.499 mm; slip peak
21.784 mm; squeeze 3.509 N/pad; M2 0.599 / M3 0.655 A) — verifier
CERTIFIED (`SIM_VERIFICATION.md` §1; source · anchor re-run · 2026-12-20).

RC2 task runs (force-regulated grip, F = 1.5·m(g+0.5g)/(2μ), m = 0.5 kg:
4.60 N/pad @ μ = 1.2, 11.04 N/pad @ μ = 0.5; μ effective values measured
in-sim by drag calibration — design 1.206/1.175, dusty 0.517/0.491, both
inside OBJECTIVE tolerances; verifier CERTIFIED §6). Table of record =
`branch_results.json` as corrected by `SIM_VERIFICATION.md` §2 (the
BUILDER_NOTES Step-3 table mis-assigned slip/rotation and Tj/I-ratio for
branches A and C — do not cite it):

| Run | 5 criteria + 4 strict | Squeeze N/pad (% target) | Slip end / peak mm | Peak rot ° | Peak I M1/M2/M3 A | Tj peak °C | max I_rms/I_cont |
|---|---|---|---|---|---|---|---|
| A μ1.2 | PASS | 4.52 / 4.53 (98%) | 5.92 / 30.32 | 51.27 | 0.386 / 0.599 / 0.643 | 57.59 | 0.200 |
| A μ0.5 | PASS | 10.83 / 10.91 (98%) | 6.71 / 28.10 | 49.07 | 0.377 / 0.599 / 0.641 | 57.57 | 0.201 |
| B μ1.2 | PASS | 4.52 / 4.54 (98%) | 6.40 / 29.27 | 51.61 | 0.483 / 0.732 / 0.699 | 58.36 | 0.298 |
| B μ0.5 | PASS | 10.85 / 10.92 (99%) | 6.80 / 27.82 | 49.57 | 0.481 / 0.732 / 0.697 | 58.36 | 0.301 |
| C μ1.2 | PASS | 4.53 / 4.55 (99%) | 7.29 / 28.16 | 51.80 | 0.448 / 0.625 / 0.344 | 57.44 | 0.189 |
| C μ0.5 | PASS | 10.86 / 10.93 (99%) | 7.00 / 27.54 | 49.65 | 0.447 / 0.625 / 0.343 | 57.44 | 0.191 |

Verifier re-ran A@μ1.2, B@μ0.5, C@μ0.5 from the model files — **bit-
identical** to the stored results (§2). Demand peaks equal clamped peaks
and are ≪ the 10 A driver peak; the parallelogram clamp and the back-EMF
rate taper never engage at whole-task torques; peak joint rates ≤
1.92 rad/s on every branch. Belt differential tension ΔT peaks ≤ 96 N in
task runs vs cap bands 189–223 N (J2) / 378–446 N (J3 inner) — bands =
ΔT at τ ∈ [6.5, 7.67] N·m over pitch radii 34.38 mm (72T) / 17.19 mm
(36T), recomputed by the verifier (§8). Absolute tight-side tension
needs the assembly pretension T0, which RC2 sets by a logged acoustic
target (S4) and does not numerically specify — assembly/G12 item.

**Finding — revolute-jaw pitch pendulum (certified real physics).** Peak
in-grasp crate rotation is 49–52° in all six runs (legacy slide jaw:
5.35°). The verifier decomposed the stored trajectories in the gripper
frame: the peak is **entirely a pitch rotation about the gripper y-axis**
(51.14° pure-y at t = 6.01 s for A μ1.2) — the crate pitch-swings in the
revolute pads during the first carry reorientation. No H1 criterion gates
on rotation, and slip endpoints stay 5.9–7.3 mm, but peak slip excursions
(27–31 mm) exceed the legacy 21.78 mm for the same reason. This is the
Option-1 jaw's dominant behavioural difference from the slide jaw and is
carried as a G14 observation, not a failure.

**Cameras (G6/G14 input).** The level front mount reproduces the verified
defect exactly (crate centre at −30.6°, out of frame at 4 of 7 poses);
the **12° down-tilt variant puts centre + 8/8 corners + TCP + target zone
in frame at all 7 poses** (−18.6°) — `fov_variants.json`, renders filed
per-variant. The tilt is the physics-supported G6 input.

## 3. The 15066 screening splits the branches (H3)

T5 crash spot re-runs per branch, verifier re-run bit-identical
(`SIM_VERIFICATION.md` §3; source · `spot_t3t5_results.json` · 2026-12-20).
Ceiling 280 N (conservative rigid-deck screening, not an Annex A
measurement — G9 decides compliance):

| Branch | Coast @ 6.2 rad/s | Driven @ 6.2 rad/s | Coast @ 1.4 rad/s | Screening |
|---|---|---|---|---|
| A (50.4:1) | 244.33 N | **258.63 N** | 51.75 N | PASS |
| B (86.4:1) | 275.99 N | **317.37 N** | 58.28 N | driven FAIL |
| C (176.4:1) | **389.05 N** | **352.11 N** | 90.86 N | FAIL both |

**The 287.60 N reconciliation (verifier ablation, §3).** The record's
legacy driven figure is 287.60 N; branch A's RC2 driven figure is
258.63 N. Ablation: with the back-EMF rate taper OFF, branch A driven
reproduces **287.5988 N bit-identically** to legacy; with the
parallelogram clamp OFF, nothing changes (the clamp never trips in this
case). The entire difference is the taper: A's rate cap is 5.41 rad/s,
the arm enters at 6.2 rad/s, and the taper leaves it essentially undriven
until it decays to 5.15 rad/s at contact. **Ruling — both numbers are
carried.** 258.63 N is the screening figure for the RC2 branch-A
controller as specified; **287.60 N remains the governing conservative
figure for bumper / G9 sizing unless and until the taper is guaranteed
present and active in the real crash scenario** (it is a firmware
behaviour keyed to a bracketed, not frozen, rate-cap parameter).
Correction to the builder's attribution: the driven ΔT peaks
(189.06 / 378.13 N) are the legacy 6.5 N·m CAPS divided by the pulley
radii, not the "clamp band edge" — the numbers coincide (the band's low
edge is also 6.5 N·m) but the mechanism of record is CAPS.

Branch B passes coast but fails driven; branch C fails both, on
reflected inertia (armature 2.94× / 12.25× branch A's by exact N²
scaling — verifier-recomputed §8). T3 tracking holds per branch and the
opposing-torque case stays ≤ 4.60 A < 10 A on all branches.

## 4. Tactile — separation robust; two hazards quantified (G11 inputs)

Battery: LPS28DFW **Mode 2** chain (0.57 Pa RMS, 200 Hz, rail
304,675 Pa — verifier confirmed the code constants; the Mode-1 0.32 Pa
figure appears nowhere, §4d). 792 trials, 15 cells
(`tactile_rc2_results.json`). The verifier recomputed the Mahalanobis
separations from the stored trial records with an independent
implementation — **exact reproduction** (MAIN noisy 6-feature:
cloth–cup 10.69 / cloth–egg 6.69 / cup–egg 7.78) — and re-ran 12 seeded
MAIN trials bit-identically (§4). Class separation survives sensor noise,
the full α sweep, the k sweep (measured in-sim: egg k 11.6/13.9/15.2,
cup 151/166/174 N/mm at LOW/MID/HIGH), and all six J6 stiction/backlash
Monte-Carlo cells.

Two hazards, both now quantified on the RC2 chain:

1. **The estimate ceiling does not bound true force on stiff contacts.**
   In MAIN noisy the Gp5 law holds the *estimate* ≤ 2.54 N while true
   per-finger force on the cup (k ≈ 166 N/mm) peaks at **13.18 N**
   (mean peak 5.57 N) through the 200 Hz / 20 ms sensor lag; cup
   P(fracture @ 6 N) = 0.075 in MAIN, 0.188 at K MID, 0.333 in the
   fric-0.15 / backlash-1° J6 cell.
2. **α under-read is the dangerous direction.** At α_true = 0.10 vs
   α_assumed = 0.35 the jaw squeezes until the biased estimate reaches
   the ceiling, driving egg true force to ≈ 8.8 N in every trial:
   **P(fracture) = 1.00 at both 6 N and 8 N.** Over-read (α_true = 0.65)
   is force-benign (the estimate itself overshoots to 3.33 N between
   updates).

Both hazards are G11 bench-calibration inputs (α and k are swept
parameters in sim, never sim-passed): the G11 rig must pin α before the
Gp5 ceiling can be credited with bounding true force, and the egg
pressure criterion under a compliant pad remains a bench item.

**Record correction — NEF prose (verifier §5, prose-only).** The legacy
record's "0.75 Pa × 25 mm² = 0.019 N/taxel" is a **1000× unit error**:
0.75 × 25e-6 m² = 1.875e-5 N/taxel. Corrected: LPS22HB 1.875e-5 N/taxel,
4.19e-5 N/finger; **LPS28DFW Mode 2: 1.425e-5 N/taxel, 3.19e-5 N/finger**
(5 taxels, √5). The battery code is SI-consistent and no sim result
changes; any "Tenzer band" comparison built on 0.019 N/taxel flips
direction at the corrected value and must be corrected wherever quoted.

## 5. Branch ranking on the axes (within H1–H4)

| Axis | A: low-Kv 50.4:1 | B: IG-42 1:24, 86.4:1 | C: IG-42 1:49, 176.4:1 |
|---|---|---|---|
| H1 task | PASS both μ | PASS both μ | PASS both μ |
| H2 slew | rated 4.69 — see §8 | rated 6.98 † | rated 3.55 † — **fails the 4.7 figure** |
| H3 screening | PASS (258.63 driven) | driven FAIL (317.37) | FAIL (389.05 / 352.11) |
| H4 clamp/thermal | Tj 57.6 °C, I_rms/I_cont 0.20 | Tj 58.4 °C, 0.30 | Tj 57.4 °C, 0.19 |
| A1 inertia | 1.00× (0.018 kg·m²) | 2.94× (0.0529) | 12.25× (0.2205) |
| A2 thermal margin | best Tj headroom per unit inertia | highest Tj, highest I²t share | coolest currents, worst inertia |
| A3/A4 | runtime re-baseline owed at freeze (RC2 C-5), not re-published here; branch motor costs as recorded in the panel record († figures unverified) | | |

† IG-42 Kt / τ_cont / slew figures are external-review-supplied and UNVERIFIABLE from
primary sources (electrical verification record D2); the G3 bench decides the branch.
Physics ranking: **A first on every axis that physics can measure** —
it is the only branch that passes H3 screening, and its H2 position is
the subject of §8. B is a viable task performer whose driven-crash
screening fails; C fails H3 outright and H2 on its rated figure.

## 6. What physics closed — and what stays bench-only

**Closed by this campaign (verified):** H1 for all three branches in
both friction worlds; the μ = 0.5 dusty design point as an in-sim
measured quantity; the T5 screening order and the taper mechanism behind
258.63 vs 287.60 N; tactile class separation across the α/k/J6 swept
ranges; the two tactile hazards quantified; the 12° camera tilt as the
G6 input; the NEF prose correction; per-stage belt ΔT bookkeeping
against the cap bands.

**Bench-only, never sim-passed (gates stand):**
- **G3 motor bench** — R_m, true Kt/Ke, I₀, stall, gearhead shock and
  **backlash** for every branch; decisive for: the B/C branch figures
  (†), the P-3 §M1 acceptance (M3 passes only if measured I₀ ≤ 0.452 A),
  and the P-5 G14 replacement (backlash modelled as an in-loop deadband
  under the joint-side AMT21 control law).
- **G11 calibration rig** — true α, pad contact stiffness k, true dusty
  μ of the physical pair, egg pressure under a compliant pad, and the
  ≥ 60-grasp egg criterion. Decisive for crediting the Gp5 ceiling.
- **G9** — ISO/TS 15066 compliance itself; sim supplies screening inputs
  only, sized on 287.60 N per the §3 ruling.
- **G13** — J4–J6 SKU freeze (stiction/backlash magnitudes here are
  labelled swept values only).
- **G15** — regen/bus proof on the oscilloscope, incl. the P-1 chopper/
  TVS separation check (0.4–0.9 V) and the P-2 E-stop topology criteria.
- **G12** — belt elastic stretch, J3 inner-belt rupture case, absolute
  tight-side tension (needs assembly T0).
- **G2/G4/G10, G6/G7/G8** — as in RC2; external review's schedule-critical pair
  (G3 bench, G7 LeRobot software owner) and the safety sequence (G4 +
  G15 bench closure before any powered motion > 1.4 rad/s) are
  panel-agreed priorities.

## 7. External review concurrence outcome — and why there is no RC3

External engineering concurrence:
**CONCUR-WITH-FOUR-TARGETED-PATCHES** — concurs with all major RC2
decisions and gates G1–G15, concedes both datasheet corrections
(DRV8873H RθJA 27.8 °C/W; LPS28DFW 0.57 Pa), explicitly does **not**
require an RC3 cycle. His four patches were independently verified from
primary sources (`./archived patch verification record`) and applied as the
dated **../DESIGN.md (Patch Addendum P-1..P-5)** (RC2's deliberated text unedited): P-1
TVS ladder corrected (SMCJ26A credited only below ~15 A; survival rests
on chopper + 4,700 µF bank), P-2 E-stop topology locked (clamp bank
driver-side of the relay; dedicated brake-rail pole), P-3 per-branch
§M1 acceptance with the M3 I₀ ≤ 0.452 A marginality disclosed and the
underived "≥ 2.2 N·m shock" figure rejected, P-4 wrist piezo line
adopted as written (480 pF precision recorded), **P-5 NOT adopted** —
the G14 margin dispute is recorded and the verifier-recommended
replacement adopted instead; the G3 backlash measurement is the decider
if external review disputes it.

**RC3 decision:** the brief required an RC3_SECTION.md delta only if the
physics ranking changes an RC2 choice. It does not: physics confirms
branch A (#1) on every measurable axis, confirms the DRV8873HPWPR /
LPS28DFW / locked-idler choices the campaign was parameterized with,
and its new evidence (B/C screening failures, the taper ruling, the
tactile hazards) tightens gates G9/G11/G14 rather than changing a
design choice. Manufacturing an RC3 delta would misstate the record.
The corrections that do exist are reporting corrections (BUILDER_NOTES
table, ΔT attribution, NEF prose) — recorded here and in
SIM_VERIFICATION.md, with the corrected values above.

## 8. Founder calls (flagged, not decided)

1. **Branch A rated slew 4.69 rad/s vs the H2 figures.** A's bracket-low
   rated slew sits 0.01 rad/s under the 4.7 rad/s SO-101 comparison
   figure, while its no-load cap (5.41 rad/s, bracket high) clears the
   4.80 rad/s in-range peak and the task itself never exceeds
   1.92 rad/s. Whether "rated ≥ 4.7" or "cap ≥ 4.80 with task headroom"
   is the operative H2 test for branch A is a weighting of a hard
   constraint — flagged for the founder; the G3 bench will in any case
   measure the true figure (4.69 is a bracket bound, not a measurement).
2. **Branch C and H2.** C's rated 3.55 rad/s fails the 4.7 figure
   outright (and C fails H3 regardless). Retaining C as documented
   fallback #3 — RC2's position — implicitly accepts a branch that
   cannot meet H2 as written; confirming or striking that fallback is a
   founder call. Physics' recommendation on the evidence: C is out on
   H3 alone; the H2 question is moot unless the founder wishes it kept
   for non-screening reasons.
3. **Axis weighting.** If the founder ever wants cost (A4) traded
   against the H3 screening margin for branch B (driven 317.37 N vs the
   280 N ceiling), that is a hard-constraint-vs-cost weighting — not
   taken here, and G9 (not this campaign) owns the compliance call.

## 9. Visual fidelity note

The founder caught (2026-12-20 13:57 CT) that an earlier x-ray cut drew
ONE belt loop: it was **RC1-summary-true, not design-true**, on belt
count (one merged loop vs three: J1 turret, J2 72T, J3 inner 36T), on
the idler (the deliberation rejected the spring idler; RC2 carries the
locked jackscrew/eccentric idler), and on the driver label (DRV8876-era
vs RC2's DRV8873HPWPR). A second defect followed (2026-12-20 15:14 CT):
belts drawn as thin lines confusable with wiring. The campaign's
corrected render (`render/`: `tx101_rc2_xray.mp4`,
watermarked copy, `still_belt_closeup.png`, `still_iso_labelled.png`)
draws all three belts as wide flat ribbon bands in distinct tints,
wiring as thin bundled tubes in a reserved yellow family, toothed
metallic pulleys, a green PCB slab labelled DRV8873HPWPR, the locked
jackscrew idler, and a persistent 9-class legend on every frame. It
**failed its first independent acceptance** (target-zone plane still
green and confusable with the PCB class in the iso still — a generator
bug that never recoloured worldbody-direct geoms, which also made a
RENDER_NOTES claim false), was fixed at the root cause in the
generator, and is now **CERTIFIED** by a fresh re-verification context
(`RENDER_REVERIFICATION.md`: all three failure points PASS;
green occurs only on the PCB; video frames sampled at 1/7/14 s carry
the legend, grey zone, yellow harness). Placement, belt widths, PCB
offset and camera framing remain schematic pending G6 CAD; belt
identity and the 72T/36T pitch radii (34.38/17.19 mm) are
record-derived. The render replays recorded physics frames through a
visual-only XML — no physics result was produced with render geoms
present.

## 10. Evidence index

`OBJECTIVE.md` (objective, pre-run) ·
`./archived builder notes` (builder record + provenance; Step-3
table superseded by SIM_VERIFICATION §2) · `branch_results.json`,
`spot_t3t5_results.json`, `tactile_rc2_results.json`,
`mu_calibration.json`, `fov_variants.json` (results of record) ·
`SIM_VERIFICATION.md` (independent verification,
CERTIFIED-WITH-CORRECTIONS) · `./archived patch verification record`
(external review patch verification) · `../DESIGN.md (Patch Addendum P-1..P-5)` (P-1…P-5) ·
`external-review concurrence record` · `render/` +
`RENDER_REVERIFICATION.md` (render CERTIFIED) ·
`../DESIGN.md`, `archived deliberation record`, `archived RC2 audit` (the design
of record). Engine: MuJoCo 4.2.0 throughout.
