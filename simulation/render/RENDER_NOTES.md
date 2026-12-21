# TX-101 RC2 x-ray render — notes

**Why this render exists.** The founder caught (2026-12-20 13:57 CT) that an
earlier x-ray render drew ONE merged belt loop, taken from RC2 §D2's one-line
summary. RC2's drive has **three distinct belts**, and the corrected render
shows all three, individually coloured and labelled. This render supersedes
the merged-loop drawing.

**Rework (founder feedback, 2026-12-20 15:14 CT).** The first version of
this render drew the belts as thin capsule tubes while the model's wiring
harness was thick red/blue tubes — visually inverted: "Cannot tell if the
purple pink lines are electric motor wires or belts." The render was
rebuilt so every part class has a distinct colour AND geometry treatment:

| Part class | Treatment in this render |
|---|---|
| J1 turret belt | Wide flat ribbon band (box-segment loop, 9 mm wide × 1.4 mm thick), matte burgundy rubber tint |
| J2 belt — 72T | Wide flat ribbon band (9 × 1.4 mm), matte burnt-orange rubber tint, wrapping the 72T pulley |
| J3 inner belt — 36T | Flat ribbon band (6 × 1.2 mm), matte dark-teal rubber tint, inboard of the J2 run |
| Wiring harness | The model's `cab_*` cable capsules, recoloured to a reserved YELLOW family (no other class uses it) and thinned ×0.55 — thin bundled tubes, thinner than every belt — PLUS (rework 2, below) a supplementary visual-only yellow bundle of the same family and treatment routed on top of each link |
| Pulleys | Light metallic discs with drawn teeth (72 teeth on the 72T disc, 36 on the 36T; ~3 mm-pitch tooth counts on the schematic pulleys) + darker hubs |
| Motors | Graphite finned cylinders (barrel + 10 fin boxes), schematic placement |
| Structure / links | Semi-transparent steel-blue shells (x-ray) |
| Driver board | Green PCB slab with dark chip blocks, labelled DRV8873HPWPR |
| Locked jackscrew idler | Small white-metal pulley + near-black eccentric pin and jackscrew screw, labelled "locked jackscrew idler (no spring idler)" — **no spring idler anywhere** (RC2 C-1) |

**Rework 2 (independent verifier FAIL, `../SIM_VERIFICATION.md` §7,
2026-12-20).** The verifier failed the iso still on three specifics; all
three are fixed in `render_rc2.py` (the generator, not a hand-edited
XML) and all deliverables were regenerated from the fixed XML:

1. **Green class confusion — root cause fixed.** The target-zone geom
   sits directly under `<worldbody>`, not under any `<body>`, so the
   first rework's recolour loop (which iterated geoms under `<body>`
   elements) never reached it, and the filed XML/stills kept its
   physics-model rgba `0.15 0.75 0.25 0.45` (bright green). The
   generator now ALSO iterates the worldbody-direct geoms
   (`wb.findall("geom")`) and sets `target_zone` to neutral translucent
   grey `0.90 0.90 0.90 0.35`. Verified in the regenerated
   `tx101_rc2_render.xml`: that is the rgba the file now carries. (The
   earlier version of these notes claimed the target zone "is rendered
   neutral translucent grey" — that claim was FALSE for the first
   rework's filed stills, exactly as the verifier ruled; it is true
   only from this rework on.)
2. **Board identification.** The PCB slab was centred in the base and
   not recognisable at iso framing, so the board leader landed on the
   turret-base disc while the only conspicuous green object was the
   target-zone plane. The PCB's vis body is now offset toward the
   camera quadrant (`pos 0.035 0.038 -0.003` in the base frame; bottom
   flush with the base-disc top), so the slab protrudes beyond the disc
   silhouette with its green top face and dark chips visible, sitting on
   the disc. Placement remains **schematic pending G6 CAD** (below).
   The iso camera was also reframed: distance 0.72 m → 0.50 m, from the
   +x/+y quadrant and above the deck, looking at the arm/base.
3. **Wiring legibility.** The model's `cab_*` harness runs on the far
   (−y) side of each link and showed only a few short segments at iso
   framing. A supplementary visual-only bundle (contype 0 /
   conaffinity 0, near-massless vis bodies, like every added geom) now
   runs in the same reserved yellow family on TOP of each link — a
   vertical drop + top bridge on the turret, then straight top runs
   along upper arm, forearm, wrist and gripper — three parallel capsule
   tubes per run, radius 0.0024 m (4.8 mm tube: thinner than the
   narrowest belt band, the 6 mm J3 ribbon, and round in section, never
   a flat band). Its routing/placement is schematic. The iso "wiring
   harness" leader is anchored on the turret-drop bundle, whose bright
   yellow vertical tubes are unmistakable at that framing (the
   upper-arm bundle's midpoint was tried first and rejected: at the
   still's pose it projects onto the belt run).

**Acceptance check (performed on the final regenerated stills, and on
frames extracted from both regenerated videos).** In
`still_iso_labelled.png` at a glance: the burnt-orange, dark-teal and
burgundy flat bands read as the three belts; the yellow tubes read as
wires in at least four places along the arm's full length (top
horizontal run, forearm-side vertical run, the pale bundle inside the
belt run, and the bright turret-drop tubes beside the J2 pulley); the
ONLY green object is the PCB slab on the base disc, with its leader
line terminating on the slab itself between its chip blocks; the
target-zone plane reads as a plain grey square on the deck. In
`still_belt_closeup.png`: the orange band wrapping the two toothed
pulleys reads as a belt, the teal inboard band as a second belt, and
the yellow tubes (left vertical run, turret-drop bundle) as wires. A
persistent on-frame legend (colour swatch → part class, all nine
classes) is composited onto **every** video frame and both stills; the
stills also carry leader-line labels anchored at projection-computed
geom positions, each terminating on the object it names (J1 → burgundy
belt at the turret pulley, J2 → orange belt at the 72T pulley, J3 →
teal belt at the 36T pulley, idler → white idler pulley, wiring → the
yellow turret-drop tubes, board → the green PCB slab). Spot-check of
the videos: a frame at t≈5.4 s from `tx101_rc2_xray.mp4` and a frame
at t≈12 s from `tx101_rc2_xray.watermarked.mp4` both show the legend,
the green PCB as the only green object, the grey target-zone plane and
the yellow harness runs.

**The three belts (record-derived identity and radii):**

| Belt | Record basis |
|---|---|
| J1 turret belt | D1 belt stage 3.0:1 × N_plan planetary (mechanical verification record D1) |
| J2 belt — 72T | 72T HTD-3M pulley, pitch radius 34.38 mm = 72 × 3 mm / 2π (mechanical verification record D1); disc drawn at exactly r = 34.38 mm on the J2 axis |
| J3 inner belt — 36T | 36T pulley, pitch radius 17.19 mm (mechanical verification record D1); disc drawn at exactly r = 17.19 mm on the J3 axis |

The c = 48T/72T = 2/3 coupling between the coaxial stages is a belt ratio
(mechanical verification record D1) — it is why the two coaxial runs are separate loops,
not one. Tension is set to a logged acoustic target at assembly (S4).

**What is schematic (NOT record-derived):** pulley and idler *placement*
along the arm, belt widths, the far/near pulley radii of each coaxial run
(only the 72T and 36T pitch radii are in the record), tooth detail beyond
count/pitch, motor placement and size, the J1 motor-pulley offset and the
J1 pulley radius (not in the record — a G6 CAD item), the PCB's exact
position/size in the base (rework 2 offsets it within the base so it
reads at iso framing — still a G6 CAD item), the supplementary top-routed
wire bundle's routing, and the iso camera framing. Pulley placement is a
G6 CAD item; radii and belt count/identity are record-derived.

**Dynamics isolation.** The render uses a separate render-only XML
(`tx101_rc2_render.xml`, generated by `render_rc2.py` from
`model_A_mu1p2_level.xml`) whose added geoms are visual-only
(contype 0 / conaffinity 0) in near-massless child bodies. That XML is used
only to replay recorded frames (`traj_A_mu1p2.json`) through `mj_forward`
for rendering; it is never stepped. No physics result in this campaign was
produced with the render geoms present.

**Files:** `tx101_rc2_xray.mp4` (1280×720, 30 fps replay of the branch-A
μ = 1.2 task run, persistent legend on every frame),
`tx101_rc2_xray.watermarked.mp4` (diagonal watermark
"zk0.bot — TX-101 RC2 physics render", ffmpeg PNG overlay),
`still_belt_closeup.png`, `still_iso_labelled.png`, `render_rc2.py`,
`tx101_rc2_render.xml`.
