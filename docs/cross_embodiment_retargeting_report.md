# TX-101 Rev 3.3f ↔ SO-101 — Cross-Embodiment Retargeting Report (`20261227-1843`)

> **Status:** `SIM_SCREENING_ONLY` — Physical bench gates **`G2`–`G15` remain `OPEN`**.
> **Decision:** **Option 1 — Keep TX-101 Rev 3.3f (`140 / 155 / 63.7 / -60 mm`, symmetric centered jaw) + Task-Space FK/IK Retargeting.** No hardware regression to Rev 2.1 (`116 / 135 / 61 / -80 mm`) is warranted on current evidence.

Reproduce locally (pure stdlib, `< 0.2 s`):

```bash
python simulation/tx101_retargeting_eval.py
pytest software/test_tx101_retargeting_eval.py -q
```

## 1. Bidirectional FK/IK Feasibility Matrix (`1,200` Seeded Poses / Envelope)

| Envelope | Direction | Feasible / Total | Retarget Rate | Failure Breakdown (`reach / j5 / jaw / ik`) |
|---|---|---:|---:|---|
| **`chess-set v1`** (`R ∈ [105, 290] mm`, `tilt ≤ 15°`, `jaw ∈ [12, 26] mm`) | **`SO-101 → TX-101 Rev 3.3f`** | **`1,200 / 1,200`** | **`100.0%`** | `0 / 0 / 0 / 0` |
| **`chess-set v1`** (`R ∈ [105, 290] mm`, `tilt ≤ 15°`, `jaw ∈ [12, 26] mm`) | **`TX-101 Rev 3.3f → SO-101`** | **`1,200 / 1,200`** | **`100.0%`** | `0 / 0 / 0 / 0` |
| **`SO-101` Full** (`R ∈ [105, 322] mm`, `tilt ≤ 20°`, `jaw ∈ [2, 40] mm`) | **`SO-101 → TX-101 Rev 3.3f`** | **`1,175 / 1,175`** | **`100.0%`** | `0 / 0 / 0 / 0` |
| **`TX-101` Full** (`R ∈ [105, 418] mm`, `tilt ≤ 20°`, `jaw ∈ [0.6, 84.6] mm`) | `TX-101 Rev 3.3f → SO-101` | `416 / 1,041` | `39.96%` | `reach=86`, `jaw_grasp=539`, `j5=0`, `ik=0` |

### Why Option 1 Wins Over Rev 2.1 Joint-Angle Parity
- **Every feasible `SO-101` task-space pose retargets `100.0%`** onto **TX-101 Rev 3.3f** (`0` reach, `J5`, jaw, or IK failures).
- **Inside the shared `chess-set v1` envelope, portability is `100.0%` both directions** (`1,200 / 1,200`!).
- **Certified contact-physics drop-in (from [`so101_dropin_sim_report.md`](so101_dropin_sim_report.md)):** Rev 3.3f doubles Rev 2.1's zero-weld pass rate (`11/35 → 22/35` vanilla / `26/35` w/ helpers; `eye_drops 3/15 → 15/15`).
- **Outside the shared envelope**, TX-101's `418.7 mm` reach (`86` poses) and `84.6 mm` parallel jaws (`539` poses) are tagged honestly as `TX-101-only` — never silently drifting community `SO-101` parity.

## 2. Absorbed `spark-9045` Chess Sim-Twin RSI Result (`20261228-0043`)
Independent MuJoCo `4.1.0` miniature smoke (`mjEQ_WELD = 0`, `replay_diff = 0.0`) tested our [`cad/tx101_slim_chess_fingertips.py`](../cad/tx101_slim_chess_fingertips.py) (`20bb7d5`):
- **`tx101_12mm_45deg`:** **`2 / 2 PASS`** (`M1_e2e4`: `1.26 mm` err / `0.00 mm` NB; `M2_d2d4`: `1.52 mm` err / `0.01 mm` NB).
- **`tx101_22mm_0deg` & `so101_std_jaw`:** `0 / 2` — pawn seated at `e4` (`1.3 mm`) then **snagged and tipped during vertical retract** (`z: 25.9 → 17.9 mm`, sliding onto `e5`).
- **Caveat:** Pure geometric/FK-IK feasibility does not replace full dynamic contact testing (`sim_success`), which remains tracked in [`so101_dropin_sim_report.md`](so101_dropin_sim_report.md) and [`challenging_tasks_benchmark.md`](challenging_tasks_benchmark.md).
