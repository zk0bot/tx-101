# TX-101 Concept C v1 — Blind 3-Seat Expert Panel Audit & Falsification Record

> **Date:** 2026-12-30 · **Status:** `ARCHITECTURAL_SCREENING_FAILED` (**`0 / 3 PASS`**)
> **Scope:** Independent blind 3-seat audit of Concept C v1 (*Inline US Ferrite PMDC Motors + Planetary + 90° Bevels inside locked `L1=140.0 / L2=155.0 / L_wrist=63.7 mm` clamshell links*).
> **Stage-1 Impact:** **NONE** — Stage-1 off-the-shelf bench cart (`GO_STAGE1_BENCH_ONLY`, `SWB-03` + `BDPG-60-110-R15` + `HTD-3M`, `main @ ac85d38`) remains **unchanged**.

---

## 1. Panel Verdict Summary

| Seat | Domain | Verdict | P0 Blockers | Core First-Principles Finding |
| :--- | :--- | :---: | :---: | :--- |
| **Seat 1** | Mechanical, CAD & DFM | **FAIL** | **5 P0** | Published US ferrite drivetrains (`Ø54×113`, `Ø45×126.4`) + real `m=1.5` bevel mounting distances (`32–42 mm`) require `160–170 mm > L1=140 mm`. Full all-pairs B-Rep check reveals 11+ static clashes (`u_spine`/`f_spine` piercing clamshells, `slew_bearing` in `base_shell`, `pedestal` vs `j2_gb`/`u_shell_lo`, `j2_motor` vs `j3_crown`, `j1_gb` vs `g2_brake`) plus articulated collisions (`J2 @ 10°`, `J3 @ 62°`, `J4 @ 46°`). |
| **Seat 2** | Thermal, Safety & Servicing | **FAIL** | **4 P0** | (1) `Ø39×15.5 mm` non-PM `G2` brake on J2 **output** shaft is bounded by Maxwell force to `≤ 1.04 N·m` (`0.35–0.8 N·m` commercial) vs `6.62 N·m` static hold (**11×–22× shortfall**); must sit on high-speed motor shaft (`0.092 N·m`), where only `1.3 mm` axial room exists. (2) At `74.5%` combined bevel×planetary efficiency, J2 continuous drops to `5.90 N·m < 6.62 N·m` (**112% cold overload**), causing ferrite `-0.20%/°C` thermal runaway (`~31 W` stall → `173–222 °C` case, PETG HDT `~70 °C` meltdown). (3) Robot tips over forward even **unloaded (`0 g` = `-54.23 mm`)**. |
| **Seat 3** | Sim-Parity, Controls & US-Sourcing | **FAIL** | **5 P0** | (1) Placeholder armatures underestimated reflected rotor inertia by `3.4×–7.4×` on `J2/J3` (`0.18 / 0.15 kg·m²`), and lateral-only H3 masked sagittal impact (`> 280 N` at `1.0 m/s` w/ `500 g`). (2) `us_sourced_drives_trade_study.md` cited stale `3.11 kg / 54:1` numbers vs `3.91 kg / 72:1 / 102:1`. (3) Rollout disabled arm link collisions and hit `7.24 / 5.04 N·m` on `55–75 g` objects. (4) Anaheim `BDPG` & Pololu are US-stocked offshore-assembled (zero-REE ferrite ≠ verified USA manufacturing COO → downgraded to `PARTIAL`). |

---

## 2. Immediate Honest Remediation Applied (Same Day)

Rather than papering over physical impossibilities, every false-green signal was converted into a permanent regression falsification guard:
1. **Complete Static Clash Matrix (`cad/tx101_concept_c_inlink_study.py`):** Expanded from 31 cherry-picked pairs to **43 pairs** including all cross-frame & spine-vs-shell checks; script now honestly reports `status: "ARCHITECTURAL_SCREENING_FAILED"` and `interference_free: false`.
2. **Physics-True Reflected Inertia, Efficiency & Tip-Over (`simulation/tx101_concept_c_physics_audit.py`):** Updated to realistic `armature` (`j1=0.005`, `j2=0.180`, `j3=0.150`), realistic `74.5%` combined bevel×planetary efficiency (`J2_CONT_NM = 5.90 N·m < 6.617 N·m` → `j2_pass: false`), both lateral and sagittal `H3` (`0.5 m/s` and `1.0 m/s` w/ `500 g`), and explicit `tips_over_unloaded_0g: true` (`-54.23 mm`).
3. **Trade Study & ADR Sync:** Updated [`docs/us_sourced_drives_trade_study.md`](us_sourced_drives_trade_study.md) (downgraded Anaheim to `PARTIAL` COO, synced exact `3.91 kg` falsification metrics) and logged **ADR-007 / Fork 6** in [`DECISIONS.md`](../DECISIONS.md).

---

## 3. Recommended Stage-2 Direction (`Concept C-Rev2` — Sculpted Circular-Dome Coaxial-Belt Hybrid)

**Recommendation (Lead Choice):** Keep the **user-approved Concept C visual aesthetic** (symmetric circular base, slim tapered 4-screw clamshell links, ZERO sticking-out motor ears, ZERO rectangular base box, ZERO desk hole) while returning the **heavy `J2/J3` ferrite motors + high-speed `SWB-03` brakes to the circular base dome** driving slim internal `HTD-3M` belts:
- **Why it resolves every P0 simultaneously:** Removes `~1.8 kg` of motor/gearbox mass from the moving links (`J2` load drops back to `~4.1–4.3 N·m` with `> 50%` thermal margin; unloaded `0 g` COM stays safely **positive** inside the base footprint), puts `SWB-03` brakes on the **high-speed motor shafts** (`~17–25 N·m` output holding margin), restores **full `±97°` elbow & `±90°` wrist ROM**, gives direct aluminum base-dome heatsinking + chimney vents, and **directly reuses 100% of the Stage-1 `SWB-03` / `BDPG-60` / `HTD-3M` bench validation hardware (`GO_STAGE1_BENCH_ONLY`)**.
- **Alternative (Stage-3 Watchlist):** Wait for retail availability of US-made rare-earth-free ferrite axial-flux pancake motors (**Conifer Motion `CTM`**, Sunnyvale CA) + **Carson Mfg / CGI Inc.** (NV) 1–2 stage US planetaries (`ODrive S1`) for a true slim single-puck China-free QDD (`Concept B` silhouette) once sub-`$180/joint`.
