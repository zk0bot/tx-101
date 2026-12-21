# TX-101 RC2 x-ray render — INDEPENDENT RE-VERIFICATION (fixed render)

Verifier: fresh independent verification context — built nothing, did not perform the
first verification. Date: 2026-12-20. Scope: only the three FAIL specifics
in `SIM_VERIFICATION.md` §7, checked at the source, not from the fixer's
report. Method: code inspection of `render/render_rc2.py` + state of the
regenerated `render/tx101_rc2_render.xml` (generator NOT re-run — stated
per the task, code + XML state accepted as evidence), direct inspection
of both stills (plus a 2× crop of the iso base area), and ffmpeg frame
extraction from both videos (main video duration 15.73 s; frames at
t = 1 s, 7 s, 14 s; watermarked copy at t = 5 s). No render file edited.

## Per-point verdicts

| Original §7 failure point | Verdict |
|---|---|
| (a) target_zone kept bright-green rgba; RENDER_NOTES "neutral grey" claim false | **PASS** |
| (b) DRV8873HPWPR leader terminated on turret-base disc; only conspicuous green object was the unlabelled zone plane | **PASS** |
| (c) Wiring not unmistakable at iso framing | **PASS** |
| **Overall render verdict** | **CERTIFIED** |

## 1. Source check (XML + generator code)

- `tx101_rc2_render.xml`: `target_zone` now carries
  `rgba="0.90 0.90 0.90 0.35"` (neutral translucent grey). The original
  physics rgba `0.15 0.75 0.25` occurs **0 times** in the file.
- Green is PCB-only: the driver-board green `0.10 0.60 0.25 1` occurs
  exactly twice — the `mat_pcb` material definition and the `pcb_board`
  geom. No other geom carries a green-class rgba. (Full rgba census of
  the XML: belts 0.45 0.10 0.12 / 0.52 0.26 0.06 / 0.05 0.36 0.36, wiring
  yellow family, structure 0.55 0.62 0.70 0.45, deck 0.35 grey, target
  zone grey above; the one orange `0.85 0.45 0.1` geom is `crate_col`,
  the task payload cube — a box, not a band, not confusable with a belt.)
- The fix is in the generator, not a hand-edit: `render_rc2.py`
  lines 329–336 add an explicit loop `for g in wb.findall("geom")`
  setting `target_zone` to `0.90 0.90 0.90 0.35`, with the comment
  naming the root cause (worldbody-direct geoms are not descendants of
  any `<body>`). A redundant `target_zone` branch also exists in the
  body loop (line ~322). `generator execution log` (EXIT:0) shows the filed
  XML, both videos and both stills were all written by that generator
  run, in that order.

## 2. Visual check — stills

**`still_iso_labelled.png`:**
- Target zone: plain light-grey square plane on the deck, lower right —
  reads as grey, not green, not a board.
- Only green scene object is the PCB slab: bright-green slab protruding
  from the base disc toward camera, dark chip blocks on its top face.
  The "DRV8873HPWPR driver board" leader terminates on the slab itself,
  between the chip blocks (confirmed in the 2× crop).
- Belts: J2 burnt-orange wide flat band wraps the large 72T pulley and
  runs up to the far pulley; J3 dark-teal band runs inboard of it; both
  read as flat ribbon bands, not lines. J1 burgundy is the smallest of
  the three (turret-base loop) but is visible in the crop as the
  dark-red band segment between the J1 pulleys, its leader terminates
  on that segment, and no other class uses burgundy — not confusable.
- Wiring: yellow family unmistakable in at least four places — top
  horizontal run along the upper arm, left vertical run, the bundle
  inside the belt run, and the bright vertical turret-drop tubes beside
  the J2 pulley. All read as thin round tubes, thinner than every belt
  band. The "wiring harness" leader terminates on the turret-drop tubes.
- Other leaders all terminate on the named object: J3 → teal belt at
  the 36T pulley wrap; J2 → orange belt at the 72T pulley edge; locked
  jackscrew idler → the small white idler pulley.
- Legend present, all 9 classes (J1, J2 72T, J3 36T, wiring, pulleys,
  motors, structure, DRV8873HPWPR board, locked jackscrew idler).

**`still_belt_closeup.png`:**
- J2 burnt-orange band and J3 dark-teal inboard band both read
  unmistakably as wide flat ribbon belts wrapping toothed pulleys.
- Wiring yellow present as thin tubes (left vertical run; turret-drop
  bundle at right of the large pulley), thinner than the belts.
- Leaders: J2 → orange belt at the large pulley; J3 → 36T pulley/belt
  wrap; idler → white idler pulley. Legend present, all 9 classes.
- PCB is mostly out of frame in this close-up (only a green corner at
  the bottom edge) — expected for a belt close-up; no green object is
  misidentified here, and no leader in this still names the board.

## 3. Video spot check

Frames extracted with ffmpeg from `tx101_rc2_xray.mp4` at t = 1 s
(early), 7 s (mid, arm edge-on), 14 s (late, crate placed on the zone),
and from `tx101_rc2_xray.watermarked.mp4` at t = 5 s (diagonal
"zk0.bot — TX-101 RC2 physics render" watermark visible):

- Persistent 9-class legend present on **every** sampled frame, both
  files.
- Green appears only on the PCB slab in every sampled frame (plus the
  legend's own board swatch).
- Target zone is the grey plane in every sampled frame — most plainly
  at t = 14 s, where the orange crate sits on the grey zone square.
- Yellow wiring runs and the orange/teal belt bands remain legible in
  all sampled poses, including the edge-on mid frame.

## 4. RENDER_NOTES.md honesty / disclosures

- The previously false claim is corrected honestly: Rework 2, point 1
  states the earlier notes' "rendered neutral translucent grey" claim
  "was FALSE for the first rework's filed stills, exactly as the
  verifier ruled; it is true only from this rework on", and gives the
  worldbody root cause. That matches the source evidence in §1 above.
- Schematic-vs-record disclosures remain accurate and complete: belt
  radii 34.38 mm (72T) / 17.19 mm (36T) are stated as record-derived
  (mechanical verification record D1); pulley/idler placement, belt widths, PCB
  position/size (including the rework-2 camera-quadrant offset), the
  supplementary wire-bundle routing, and the iso camera framing are
  all disclosed as schematic pending G6 CAD. No new record-derived
  claim is made for any of them.

## Overall

All three original §7 failure points are fixed at the source (generator
+ regenerated XML), in both stills, and in the sampled video frames.
**Render verdict: CERTIFIED.**
