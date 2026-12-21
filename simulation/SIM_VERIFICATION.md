# TX-101 RC2 physics campaign — SIM VERIFICATION (independent verifier)

Verifier: separate independent verification context (builder ≠ verifier), 2026-12-20.
Method: all decisive sims re-run **from the model files / scripts** in an
isolated copy (`<isolated-verification-workdir>/`, builder files untouched), MuJoCo
4.2.0 venv `<mujoco-4.2.0-venv>/`, task/anchor runs under `xvfb-run -a`,
`MUJOCO_GL=glfw`; spot/battery under `MUJOCO_GL=osmesa`. Heavy re-runs ran
as the transient systemd unit `isolated verification runner` (system scope) and were
read back from their output files. Re-run outputs were compared
field-by-field against the builder's stored JSONs.

## Per-item verdict table

| # | Item | Verdict |
|---|---|---|
| 1 | Step 0 regression anchor | **CERTIFIED** |
| 2 | RC2 task runs A@μ1.2, B@μ0.5, C@μ0.5 (of 6) | **CERTIFIED-WITH-CORRECTIONS** (physics certified; BUILDER_NOTES Step-3 table mis-reports slip/rotation/Tj/I-ratio — corrected table below) |
| 3 | T5 spot re-runs + 287.60 N reconciliation | **CERTIFIED-WITH-CORRECTIONS** (figures certified; builder's "clamp band edge" attribution is wrong — see §3) |
| 4 | Tactile battery (MAIN noisy + α sweep claims) | **CERTIFIED** |
| 5 | NEF unit arithmetic | **CERTIFIED-WITH-CORRECTIONS** (1000× prose error confirmed; prose-only, code SI-consistent) |
| 6 | μ calibration | **CERTIFIED** |
| 7 | Render acceptance (two stills) | **FAIL** (specifics in §7) |
| 8 | Provenance spot-check | **CERTIFIED** (6/6 traced; two mis-attributions cross-referenced to §2/§3) |

**Overall verdict: the physics campaign is CERTIFIED-WITH-CORRECTIONS.
The render deliverable (item 7) FAILS acceptance and is NOT certified.
Nothing in items 1–6 or 8 blocks the physics conclusions; the corrections
are reporting/attribution corrections, plus the item-3 ruling that both
crash numbers must be carried (below).**

---

## 1. Step 0 anchor — CERTIFIED

Re-ran `anchor/run_anchor.py` (unmodified legacy assembly exam path).
Result: **PASS 5/5**, and every headline figure within 2% of
`regression anchor verification record` — in fact within 0.03%:

| Figure | Legacy record | My re-run | Δ |
|---|---|---|---|
| Zone offset centre distance | 14.50 mm | 14.499 mm (offset 7.036, 12.678 mm) | 0.01% |
| Slip peak excursion | 21.78 mm | 21.784 mm (endpoint 10.083 mm, rotation 5.351°) | 0.02% |
| Squeeze steady carry | 3.51 N/pad | 3.509 / 3.510 N per pad | 0.03% |
| Peak currents M2 / M3 | 0.599 / 0.655 A | 0.5988 / 0.6551 A | 0.03% |

## 2. Task runs — CERTIFIED-WITH-CORRECTIONS

Re-ran `run_rc2_task.py` for **A @ μ=1.2, B @ μ=0.5, C @ μ=0.5** from the
shipped XMLs. **All three re-run result files are bit-identical to the
builder's stored `results_*.json`** (full-dict equality), including
PASS 5/5 criteria **and** all 4 strict variants in each run. Corrected
figures (from the re-runs; these are the values of record):

| Run | Squeeze (pad R/L median, % of target) | Slip end / peak mm | Peak rot ° | Peak currents M1/M2/M3 A | Tj peak °C (max) | Belt ΔT J2/J3 N | max I_rms/I_cont |
|---|---|---|---|---|---|---|---|
| A μ1.2 (target 4.60 N) | 4.516 / 4.529 N (98.2 / 98.5%) | 5.92 / 30.32 | 51.27 | 0.386 / 0.599 / 0.643 | 57.59 | 64.4 / 95.6 | 0.200 |
| B μ0.5 (target 11.04 N) | 10.848 / 10.919 N (98.3 / 98.9%) | 6.80 / 27.82 | 49.57 | 0.481 / 0.732 / 0.697 | 58.36 | 64.4 / 95.4 | 0.301 |
| C μ0.5 (target 11.04 N) | 10.864 / 10.933 N (98.4 / 99.0%) | 7.00 / 27.54 | 49.65 | 0.447 / 0.625 / 0.343 | 57.44 | 82.1 / 96.0 | 0.191 |

Squeeze targets verified from the stated law: F = 1.5·0.5·(9.81+0.5·9.81)/(2μ)
= 4.598 N @ μ=1.2 and 11.036 N @ μ=0.5 ✓. Clamp and rate-taper steps = 0 in
all three re-runs; demand peaks = clamped peaks, ≪ 10 A driver peak ✓.

**Correction (reporting, not physics):** the Step-3 table in
archived builder notes does **not** match the builder's own stored JSONs or my
re-runs. Its squeeze, current and belt-ΔT columns are correct, but the
slip / peak-rotation values are mis-assigned across rows (e.g. it reports
A μ1.2 as slip 7.27/28.6 mm, rot 49.1° — the re-run/stored values are
5.92/30.32 mm, 51.27°; it reports C μ0.5 slip end 5.93 mm vs actual
7.00 mm), and its Tj / I_rms-over-I_cont columns are wrong for branches A
and C (A: notes 57.1 °C / 0.30 vs actual 57.59 °C / 0.200; C: notes
56.8 °C / 0.20 vs actual 57.44 °C / 0.191). Use the table above (=
`branch_results.json`, re-run-verified), not the BUILDER_NOTES table.

**49–52° peak in-grasp rotation — REAL physics, pitch pendulum, not an
artefact and not yaw.** I decomposed the crate's rotation relative to the
gripper from the stored `traj_*.json` frames (FK via the shipped XMLs,
rotation vector in the gripper frame, reference = first both-pads-loaded
frame). For A μ1.2 the maximum pure-axis excursion is the **gripper
y-axis (pitch) component: 51.14° at t = 6.01 s, at which instant the total
relative rotation is 51.14° — i.e. the rotation is entirely about the
gripper y-axis** (B μ0.5: 49.44°; C μ0.5: 49.54°, same instant/axis). This
matches the builder's reported peak-rotation figures (51.27 / 49.57 /
49.65°) and the diagnosis: the crate pitch-swings in the pads during the
first carry reorientation. It is genuine physics of the revolute jaw +
force-regulated grip, and no H1 criterion gates on it. (A larger ~80°
relative rotation appears at t ≈ 14 s in my decomposition, but that is
the placed crate's final orientation vs the grasp reference — post-release,
not in-grasp.)

## 3. T5 spot re-runs + the 287.60 N reconciliation — CERTIFIED-WITH-CORRECTIONS

Re-ran `spot_t3t5.py` in full; **all branch outputs bit-identical to
`spot_t3t5_results.json`**. T5 @ 6.2 rad/s (280 N screening ceiling):

| Branch | Coast | Driven | Ceiling |
|---|---|---|---|
| A | 244.33 N | **258.63 N** | PASS both |
| B | 275.99 N | **317.37 N** | driven FAIL |
| C | 389.05 N | **352.11 N** | FAIL both |

(Coast @ 1.4 rad/s: A 51.75 N — reproduces the certified 52 N; B 58.28 N;
C 90.86 N.) Builder's Step-5 figures confirmed exactly.

**Why A driven is 258.63 N, not the legacy 287.60 N — ablation-verified.**
I re-ran the legacy `run_exam.py` driven crash (287.5988 N, reproduced
exactly) and the RC2 branch-A case with single changes disabled:

- RC2 A driven as built: **258.6278 N**, J2 rate at first contact 5.150 rad/s.
- RC2 A driven with **rate taper OFF: 287.5988 N — bit-identical to legacy**,
  J2 rate at contact back to 5.980 rad/s.
- RC2 A driven with **parallelogram clamp OFF: 258.6278 N — unchanged**;
  the clamp's first-trip time is `None` in every variant (it never engages
  in this case).

So the **entire** 287.60 → 258.63 N difference is the RC2 **back-EMF rate
taper**: branch A's rate cap is 5.41 rad/s and the taper zeroes drive
torque in the direction of motion over the top 10% of the cap (above
4.869 rad/s); the arm enters at 6.2 rad/s, above the cap, so it is
essentially undriven until it decays to 5.15 rad/s at contact. The clamp
contributes nothing; the armature contributes nothing (branch A armature
0.018 kg·m² = legacy value, and the taper-off run is bit-identical to
legacy, which also proves the j1–j3-only armature scoping and the
3.5 A → 10 A driver-peak change — a verdict-only constant — have zero
effect on this force).

**Correction to BUILDER_NOTES:** the claim that in the T5 driven cases
"ΔT peaks hit the clamp band edge" is mis-attributed. The driven ΔT peaks
(189.06 / 378.13 N) are the **legacy CAPS limit** 6.5 N·m divided by the
pulley radii (6.5/0.03438 = 189.06; 6.5/0.01719 = 378.13); the
parallelogram clamp never trips. The band's low edge is also 6.5 N·m, so
the numbers coincide — but the mechanism on record should be CAPS, not
the clamp.

**Ruling — both numbers must be carried; they are different cases.**
258.63 N is the correct screening figure **for the RC2 branch-A
controller as specified** (CAPS + parallelogram clamp + back-EMF taper).
287.60 N is the correct figure for the **same arm with the legacy
controller (no taper)** and remains the governing conservative number for
bumper / G9 sizing **unless and until the taper is guaranteed present and
active in the real crash scenario** (it is a firmware behaviour keyed to
the 5.41 rad/s bracket-high rate cap — a parameter the record itself
flags as bracketed, not frozen). Dropping 287.60 N from the screening
record on the strength of the taper alone would repeat, in reverse, the
completeness error independent re-derivation found in RC1. Screening set of record:
A coast 244.33 / A driven-with-taper 258.63 / A driven-no-taper
(legacy) 287.60 N; B driven 317.37 N and C coast 389.05 / driven
352.11 N exceed the 280 N ceiling regardless.

## 4. Tactile battery — CERTIFIED

(a) **Independent recomputation from the stored trial records** (my own
pooled-within-class-covariance Mahalanobis implementation, not the
builder's code) on `tactile_rc2_results.json` MAIN_noisy trials reproduces
the stored separations **exactly**: 6-feature **10.69 / 6.69 / 7.78**
(cloth–cup / cloth–egg / cup–egg); subset 8.15 / 6.37 / 3.87. α_true=0.10
cell also reproduces exactly (4.64 / 12.10 / 9.08).
(b) **Seeded spot re-run**: 12 MAIN_noisy trials (i = 0, 1, 17, 39 per
class, seeds per the stored scheme) re-run through `run_trial` — all 12
**bit-identical** to the stored records (features and peak forces).
(c) Aggregates recomputed from stored records: MAIN cup **peak true
per-finger force 13.182 N** (mean peak 5.572 N) while **max estimate =
2.54 N** (builder's "≤2.55 N" ✓ — the 2.5 N ceiling binds the estimate,
not the true force, as claimed). α_true=0.10 egg: **P(fracture) = 1.00 at
both 6 N and 8 N** (peak true 8.806 N, estimate ≤ 2.514 N) ✓.
(d) **Sensor chain**: code constants are LPS28DFW **Mode 2** —
`NOISE_PA = 0.57`, `SENSOR_HZ = 200.0`, `RAIL_PA = 304675.0`,
`A_EFF_M2 = 25e-6` (`tactile_battery_rc2.py` lines 90–94; also the stored
JSON's `sensor_model`). The Mode-1 0.32 Pa figure appears nowhere in the
chain. ✓

## 5. NEF unit arithmetic — CERTIFIED-WITH-CORRECTIONS (prose-only)

SI check: 0.75 Pa × 25 mm² = 0.75 × 25e-6 m² = **1.875e-5 N/taxel**. The
legacy prose figure "0.019 N/taxel" is a **1000× unit error** (it is the
value in millinewtons mislabelled, equivalently Pa·mm² treated as N).
Corrected values at A_eff = 25 mm²:

| Sensor | Noise | NEF per taxel | NEF per finger (5 taxels, independent Gaussian, √5 × per-taxel) |
|---|---|---|---|
| LPS22HB | 0.75 Pa RMS | **1.875e-5 N** | **4.19e-5 N** |
| LPS28DFW Mode 2 | 0.57 Pa RMS | **1.425e-5 N** | **3.19e-5 N** |

Note the legacy per-finger "σ ≈ 0.042 N" inherits the same error
(√5 × 0.019 = 0.0425); the corrected per-finger NEF is 4.19e-5 N for the
LPS22HB chain. **The battery code is SI-consistent and its results are
unaffected**: pressure is formed as p = α·F/A_EFF (Pa), noise is added in
Pa, and the force estimate is Σ(reading)·A_EFF/α_assumed
(`tactile_battery_rc2.py` lines 240–261) — no factor of 1000 anywhere in
the computation path. **Ruling: prose-only correction** — the legacy
record's NEF wording (and any "inside/above the Tenzer band" comparison
built on 0.019 N/taxel, which flips direction at the corrected value)
must be corrected; no sim result changes.

## 6. μ calibration — CERTIFIED

Stored `mu_calibration.json` (builder's rigs; values read from the file,
tolerances from OBJECTIVE.md H1):

| Variant | μ_eff crate–deck | μ_eff pad–crate | Tolerance | In tolerance? |
|---|---|---|---|---|
| design (v = 1.175) | 1.2063 | 1.1752 | 1.20 ± 0.03 → [1.17, 1.23] | ✓ both (pad pair sits 0.005 above the lower edge) |
| dusty (v = 0.4813) | 0.5166 | 0.4906 | 0.50 ± 0.02 → [0.48, 0.52] | ✓ both |

Combination rule: the stored probes are symmetric under swapping the two
geoms' coefficients and track the larger one — (0.5, 1.0) and (1.0, 0.5)
both → 1.0328; (2.0, 0.9) and (0.9, 2.0) both → 2.0067 — consistent with
**element-wise maximum**, and the calibration code does use a single
shared coefficient v for deck+crate+pads, which is only valid under that
rule. Claim confirmed as stated. (Caveat carried from the builder's own
disclosure: the pad–crate figure rests on the velocity-break slip
criterion, not the 0.5 mm displacement criterion — disclosed in
`mu_calibration.py`, not hidden.)

## 7. Render acceptance — FAIL

Inspected `render/still_belt_closeup.png` and
`render/still_iso_labelled.png` directly.

Passes: the **legend is present on both stills and covers all nine
classes** (J1 turret belt, J2 belt 72T, J3 inner belt 36T, wiring
harness, pulleys, motors, structure, DRV8873HPWPR board, locked
jackscrew idler). In the **closeup**, the J2 burnt-orange band and the J3
dark-teal inboard band read unmistakably as **wide flat ribbon belts**
wrapping toothed pulleys — not lines — and the wiring appears as thin
yellow bundled tubes, thinner than every belt, in the reserved yellow
family. That still passes.

FAIL specifics (any one suffices under the stated rule; all are in the
iso still / render source):

1. **A class-confusable green object**: `still_iso_labelled.png` contains
   a large bright-green translucent plane (the target-zone marker) that
   reads as the PCB class — green is reserved for the driver board.
   Root cause in source: `tx101_rc2_render.xml` still carries
   `target_zone` at its original physics-model rgba
   `0.15 0.75 0.25 0.45` (green); the neutral-grey recolour in
   `render_rc2.py` (line ~308) iterates geoms under `<body>` elements and
   never reaches the target_zone geom, which sits directly under
   `<worldbody>`. **RENDER_NOTES' claim that the target zone "is rendered
   neutral translucent grey" is false for the filed stills.**
2. **Board identification is inverted in the iso still**: the only
   conspicuous green object is the unlabelled target-zone plane, while
   the "DRV8873HPWPR driver board" leader line terminates on the
   turret-base disc, where no green PCB slab is recognisable at that
   framing. A viewer will identify the green plane as the board.
3. **Wiring is not unmistakable in the iso still**: only a few short
   yellow segments are visible near the wrist; at that framing the
   harness cannot be picked out at a glance, contrary to the acceptance
   wording (it is fine in the closeup).

Required rework: fix the recolour to cover worldbody-direct geoms
(target zone → neutral grey as intended), re-render, and re-check the
iso framing for board and wiring legibility. The video files were not
re-inspected frame-by-frame; the same target-zone defect will be present
in every frame rendered from this XML.

## 8. Provenance spot-check — CERTIFIED

Six numbers from the BUILDER_NOTES provenance table traced and
recomputed; all trace to their cited source and recompute correctly:

1. **T1 (branch A) = 7.67 N·m** — N·η·Kt·I_lim = 50.4 × 0.78 × 0.065 ×
   3.00 = 7.665 ✓ (OBJECTIVE.md branch table / RC2 E2).
2. **Belt ΔT cap bands 189–223 N (J2) / 378–446 N (J3)** — τ/r at
   τ ∈ [6.5, 7.67]: 189.06 / 223.08 and 378.13 / 446.19 ✓; pulley radii
   themselves recompute: 72×3 mm/2π = 34.377 mm, 36×3 mm/2π = 17.189 mm ✓
   (mechanical verification record D1).
3. **Squeeze targets 4.60 / 11.04 N** — from SF·m(g+a)/(2μ), SF = 1.5,
   m = 0.5 kg, a = 0.5 g: 4.598 / 11.036 N ✓ (OBJECTIVE.md).
4. **Armature B 0.0529 / C 0.2205 kg·m²** — 0.018 × (86.4/50.4)² =
   0.05290; 0.018 × (176.4/50.4)² = 0.22050 ✓ (N² scaling as cited).
5. **θ_open = 0.2455 rad** — asin(0.016/0.0658) = 0.24557 ✓. Jaw gains:
   KP_θ = 2500 × 0.0658² = 10.824 ≈ 10.82 N·m/rad ✓.
6. **LPS28DFW Mode 2 (0.57 Pa, 200 Hz, rail 304,675 Pa)** — matches
   mechanical verification record §D5 / ST DS13317 as cited, and matches the battery
   code constants (§4d) ✓.

No traced number failed, and no underived constant was found in the
provenance table. The two numbers in BUILDER_NOTES that do **not** trace
are outside that table: the Step-3 table's slip/rotation/Tj values (§2
correction — they match no stored result file) and the "clamp band edge"
attribution for T5 ΔT (§3 correction). Both are corrected above.

---

*Verifier re-run artifacts (isolated copies, not builder files):
`<isolated-verification-workdir>/` (anchor + A μ1.2 / B μ0.5 / C μ0.5 task results,
spot_t3t5_results.json — all bit-identical to the builder's stored
files), `<isolated-verification-workdir>/t5_ablation.py`, `<isolated-verification-workdir>/tactile_recompute.py`,
`<isolated-verification-workdir>/tactile_subset.py`, `<isolated-verification-workdir>/rot4.py`. No builder file was
modified; this file is the only addition to `./`.*
...[truncated 8530 chars]