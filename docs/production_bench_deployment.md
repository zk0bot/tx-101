# TX-101 Rev 2 Production Bench Deployment Guide (Soup-to-Nuts, Post-Audit)

> **Status:** `SIM_SCREENING_ONLY` — **`G2–G15` OPEN before cutting metal or running unsupervised hardware.**
> All geometry, mounting forces, power/E-stop dynamics, and **4 new adversarial CI audit guards** below are verified in digital simulation (**OpenCASCADE `build123d`**, **Blender 4.2.23 Cycles OptiX**, **MuJoCo 4.2.0**, and **`pytest`** — **`137 passed in 2.48 s`**).

[![Watch zk0.bot · TX-101 Rev 2 Branded Deep-Dive, Mission & Bench Deployment Explainer (8:28)](https://img.youtube.com/vi/w1o_Zr0UoN4/maxresdefault.jpg)](https://youtu.be/mNg6NmWPHKw)

*(Watch the **[8:28 zk0.bot Branded Deep-Dive, Mission & Bench Deployment Explainer](https://youtu.be/mNg6NmWPHKw)** or the **[20 s Rev 2 Photorealistic Animated Powertrain & MuJoCo-in-Blender Physics Reel](https://youtu.be/w1o_Zr0UoN4)**.)*

---

## 1. Bench Parameters & Workspace Envelope

| Parameter | Specification | Rationale |
|---|---|---|
| **Clear Workspace Zone** | **`760 × 700 × 550 mm`** (D × W × H) | Covers audited true **`R_max = 480 mm`** reach + rear `±110°` dead zone + E-stop margin |
| **Benchtop Thickness Range** | **`15 – 65 mm`** | Zero-drill clamps fit IKEA (`34 mm`), butcher block (`38 mm`), and lab benches (`50 mm`) |
| **C-Clamp Cable Clearance** | **`≥ 29 mm` inboard (`X=-170` vs pads `-225..-199`)** | Prevents crushing the `14 AWG` `24 V` power bus under rear C-clamps |
| **ESD Workspace Mat** | `4.75 mm` thick (`388 × 360 mm`) | Brings crate and target zone flush with `fixed_base_plate_6061` (`Z = 0.0 mm`) |
| **Overturn Demand (`2.5×` E-stop)** | **`≈ 12.1 N·m`** (`0.5 kg` @ `0.40 m`) | Static cantilever + peak E-stop deceleration multiplier |
| **E-Stop Box (`G4`) Position** | **`(+495, -295) mm` (`R = 576 mm`)** | Strictly outside `480 mm` true arm reach; Mini-PC at `(+455, +280)` (`R = 534 mm`) |
| **Rear Dead Zone (`|θ| = 119°`)** | IP2X PSU `(-150, +268)` · `B6` dock `(-150, -268)` | Strictly outside `J1 ±110°` mechanical hard stops |
| **3-Camera Layout (SSOT)** | `top_cam` `(110, 100, 550)`, `front_cam` `(532, 0, 220, 12°)`, dorsal `wrist_cam` on `roll_j5` | `≤ 18 mm` CAD↔MuJoCo parity; rigid `3030` gusseted boom + edge clamp |

---

## 2. Four Ways to Mount TX-101 to Any Bench (Like SO-101)

> **Recommended Default — Mode 1 (Dual Forged Steel C-Clamps):** Mirrors SO-101's zero-drill workflow on any desk (`15–65 mm`), delivers **`9.6×` nominal overturning SF** (`≥ 3.0×` target) with **`0.012 mm` live MuJoCo base slide**, and lets solo garage founders move stations without drilling holes.

| Mode | Mounting Hardware | Live MuJoCo Free-Base Test (`600` steps, `μ=0.35/0.70`) | Analytical Overturn SF (`2.5×` E-stop) | Allowed Speed Modes |
|---|---|---|---|---|
| **Unclamped Control** | `0 N` preload (`μ = 0.35` wood) | **FAIL:** **`91.17 mm` slide**, **`5.40°` tilt**, crate off **`961.3 mm`** | `< 1.0×` | **BANNED** |
| **Mode 1 · Recommended ★** | **2× Forged Steel C-Clamps** (`≥ 400 N` ea., `3 mm` EPDM pads) | **PASS:** **`0.012 mm` slide**, **`0.043°` tilt**, crate err **`14.95 mm`** | **`9.6×` nominal** (`≥ 3.0×` target) | Collab & Guarded Fast |
| **Mode 2 · Permanent Lab** | `4× M6×55 SHCS` + fender washers + nylocs (`100×100` VESA / `25 mm` optical breadboard) | Rigidly bolted | **`≥ 10.0×` proof** | Collab & Guarded Fast |
| **Mode 3 · Extrusion Rig** | `4× M6×16 SHCS` + drop-in M6 T-nuts (`2020/4040` T-slot) | Rigidly bolted | **`≥ 8.0×` rated** | Collab & Guarded Fast |
| **Mode 4 · Portable Demo** | `7 kg` weighted Sorbothane plate (`μ = 0.70`) | **PASS (Collab):** **`0.138 mm` slide**, **`0.014°` tilt**, crate err **`11.81 mm`** | `≥ 1.8×` Collab / **`< 1.5×` Fast** | **COLLABORATIVE ONLY (`≤ 1.4 rad/s`)** |

---

## 3. Three Ways to Power + Fail-Safe `G4` / `G15` E-Stop

> **Recommended Default — Mode A (`24 V / 15 A` Wall PSU):** Powers uninterrupted `24/7` autonomous frontier-model loops with **`≥ 1.35×` peak headroom** (`360 W` vs `257 W` worst-case combined peak) and saves **`$95–$159`** over battery packs on stationary desks.

1. **Mode A · Recommended ★ — `24 V / 15 A` (`360 W`) Enclosed Wall PSU (`LRS-350-24` class):** IEC-C14 PE-grounded AC mains → `15 A` inline fuse → `K1` dual-pole force-guided E-stop relay (`G4`).
2. **Mode B · Optional Mobile UPS — Modular `B6` `18–20 V` Tool-Battery / LiFePO4 Dock:** Keyed `XT60` jumper with ideal-diode OR-ing (**`≤ 2.0 ms` switchover**, `< 5%` droop, **`3.7–5.2 h` runtime**, `~4.3 h` planning).
3. **Mode C · Commissioning — Current-Limited Bench Lab PSU:** `24.0 V`, `3.0 A` hard current cap for safe `G3`/`G15` first power-on and PCB bring-up.

### Mandatory `P-2` Safety Rules (Verified in Sim)
- **Downstream Regen Protection (`G15`):** `≥ 4,700 µF` (`≥ 50 V`) bulk capacitor bank, active **`28.5 V` MOSFET brake chopper** (`3.3 Ω` `HS25` shunt), and `SMCJ26A` TVS sit **downstream** of `K1` Pole 1 — bounding `1.45 J` regen `< 35 V` cap-only and `< 33 V` with chopper active.
- **Fast-Decay `0 W` Spring Brakes (`G4`):** Pole 2 independently breaks the `24 V` brake rail into a **`24 V` Zener/TVS + blocking diode** clamp (**`3.54 ms`** drop-out vs **`18.56 ms`** sluggish bare diode — **bare diodes are banned**).
- **Hardware Disable:** `K1` auxiliary contact pulls `DRV8873` `nSLEEP/DISABLE` immediately on E-stop press (manual reset only).

---

## 4. Single-Cable PC / Jetson Control & `tx101-doctor` Pre-Flight

- **One Isolated Data Cable (`W-10`):** Galvanically isolated `USB-C 2.0` (`240 kbps` used at `50 Hz` stream, `< 25%` of `2 Mbps` CDC budget) from Linux Mini-PC or Jetson Orin Nano to the `1 kHz` on-arm MCU (`STM32G474RE` / `F280049C`).
- **Watchdog Safety:** Missing host heartbeat for **`> 100 ms`** triggers on-arm `SAFE_HOLD` + `0 W` spring brake lock.
- **3-Camera Hub (`W-11`):** One powered `USB-3.0` hub carries `top_cam`, `front_cam`, and `wrist_cam` (`640×480 @ 30` MJPEG, `< 120 Mbps` total), pinned persistently by `/dev/v4l/by-path/` symlinks.
- **Software Compatibility:** Drop-in `TX101Robot` LeRobot v3 subclass boots strictly in **`SafetyMode.COLLABORATIVE` (`≤ 1.4 rad/s`)**; preserves SO-101 dataset reuse (`Rev 2.1` baseline `L1 = 116 / L2 = 135 mm`; **`Rev 3.3f`** reach-balanced candidate `L1 = 140 / L2 = 155 / L_wrist = 63.7 mm` in [`cad/tx101_rev33f_ssot.json`](../cad/tx101_rev33f_ssot.json)) and uninterrupted VLA/frontier-model loops.
- **`tx101-doctor` Automated Pre-Flight (`tx101_preflight_check`):** Blocks arming on any of: `ESTOP_ACTIVE`, `V_bus` outside `22.8–25.2 V`, `AMT21` fault, coaxial belt slip `|r2|` or `|r3| ≥ 2.5°`, stale camera `> 200 ms`, or host heartbeat `> 100 ms`.

---

## 5. Complete A-to-Z Fastener & Hardware Schedule (`114` Total Fasteners)

*Source of truth: [`tx101_soup_to_nuts_manifest.json`](tx101_soup_to_nuts_manifest.json)*

| Group | Location | Fastener / Hardware Spec | Qty | Threadlocker / Torque |
|---|---|---|---:|---|
| `F-01` | TX-101 base ↔ Universal sub-plate | ISO 4762 `M6×16` SHCS + DIN 125 M6 washer + DIN 985 M6 nyloc | 4 | Nyloc · `8.0 N·m` |
| `F-02` | Mode 2 VESA / optical bench (alt) | ISO 4762 `M6×55` SHCS + DIN 9021 fender washer + M6 nyloc | 4 | Opt. 243 · `8.5 N·m` |
| `F-03` | Mode 3 `4040` T-slot mount (alt) | ISO 4762 `M6×16` SHCS + DIN 125 washer + M6 T-nut | 4 | Loctite 243 · `8.0 N·m` |
| `F-04` | Mode 1 Dual steel C-clamps ★ | Forged steel `65 mm` opening, `≥ 400 N` ea., `3 mm` EPDM pads | 2 | Hand-lock T-handle |
| `F-05` | Pedestal standoffs → stator ring | ISO 4762 `M4×45` SHCS + DIN 125 M4 washer | 4 | Loctite 243 · `2.4 N·m` |
| `F-06` | `J1` flanged hollow spindle → turret deck + gussets | ISO 4762 `M4×12` SHCS + DIN 125 M4 washer | 14 | Loctite 243 · `2.4 N·m` |
| `F-07` | `M1/M2/M3` primary motor flanges (`M1` flush FHCS) | ISO 10642 `M3` FHCS (`M1`) + ISO 4762 `M3×10` (`M2/M3`) | 12 | Loctite 243 · `1.8 N·m` |
| `F-08` | `M2/M3` `0 W` spring brake endbells | ISO 4762 `M3×8` SHCS | 6 | Loctite 243 · `1.1 N·m` |
| `F-09` | `ADR-08` `J2` hubs & `72T` drive clamp | ISO 4762 `M3×10` SHCS | 10 | Loctite 243 · `1.1 N·m` |
| `F-10` | `F2` **`upper_j2`** belt hatch + TPU gasket (PEM nuts) | ISO 4762 `M3×8` SHCS + `4× CLS-M3-2` PEM nuts | 4 | None (serviceable) · `0.9 N·m` |
| `F-11` | Centered forearm `J4` & forward `J5` motor flanges | ISO 4762 `M2.5×8` / `M3×8` SHCS | 12 | Loctite 243 · `0.8 N·m` |
| `F-12` | `J6` ISO `m=1.25` gear yoke, shrouds & jaw root bolts | ISO 4762 `M3×8` SHCS + `4×` `Ø5×22.6` ISO 8734 pins | 8 | Loctite 243 · `0.9 N·m` |
| `F-13` | `DRV8873` PCB standoffs + IP2X shroud | `M3×6` brass standoffs + ISO 7380 `M3×6` BHCS | 8 | None · `0.6 N·m` |
| `F-14` | `G4` E-stop box lid & bench | `M4×12` SHCS (4× lid) + `M5×16` bench (2×) | 6 | None · `1.5 N·m` |
| `F-15` | IP2X PSU enclosure lid, IEC inlet & bench mount | `M4×12` SHCS + `2× M4` bench tie-down | 6 | None · `1.2 N·m` |
| `F-16` | Cable routing P-clips (`6×` PETG, surface-mounted) | ISO 7380 `M4×12` BHCS + DIN 125 M4 washer | 6 | None · `1.0 N·m` |
| `F-17` | `top_cam` `3030` mast C-clamp + `front_cam` edge clamp | Dual aluminum desk C-clamps + `2× 1/4"-20` thumbscrews | 4 | Hand-lock |

---

## 6. Complete A-to-Z Wire & Cable Harness Schedule (`11` Routes)

| ID | Route | Spec & Gauge | Shielded | Connector | Length | Rating |
|---|---|---|---|---|---:|---|
| `W-01` | AC Mains → `LRS-350-24` | `18 AWG` 3-cond IEC-C14, PE bonded | No | IEC-C14 / NEMA 5-15P | `1.80 m` | `125/250 VAC, 10 A` |
| `W-02` | PSU `24 V` → `G4` E-Stop Input | `14 AWG` silicone twin + `15 A` fuse | No | Fork lugs + `XT60` | `0.55 m` | `24 VDC, 15 A` |
| `W-03` | E-Stop Pole 1 → TX-101 `P-2` Bus | `14 AWG` silicone twin | No | Keyed Amass `XT60` | `0.45 m` | `24 VDC, 15 A (360 W)` |
| `W-04` | E-Stop Pole 2 → `J2/J3` `0 W` Brakes | `18 AWG` orange twin + `24 V` TVS+D | No | 2-pin JST-SM / Molex | `0.65 m` | `24 VDC, 2 A` |
| `W-05` | E-Stop Aux → MCU `nSLEEP` | `22 AWG` twisted pair (green/white) | Yes | `JST-XH` 2-pin | `0.50 m` | `3.3 / 5 V` logic |
| `W-06` | Optional `B6` UPS → OR-ing Header | `14 AWG` silicone twin (`≤ 2 ms` OR-ing) | No | Keyed Amass `XT60` | `0.50 m` | `18–24 VDC, 15 A` |
| `W-07` | Base PCB → `J1..J6` Motors | `20 AWG` high-flex silicone pairs (5 segs) | No | Molex Micro-Fit 3.0 | `0.90 m` | `24 VDC, 4 A/ch` |
| `W-08` | Base MCU → `AMT21` RS-485 & Home | `26 AWG` shielded twisted pair | Yes | `JST-GH` locking | `0.95 m` | `5 VDC` logic |
| `W-09` | `J5` Roll → `G11-FTO` Daughter PCB | `28 AWG` high-flex PTFE/silicone | Yes | Keyed `XT30` + `JST-GH` | `0.25 m` | `3.3/5 V, ≥ 320°` |
| `W-10` | Host PC / Jetson → TX-101 MCU | Galvanically isolated `USB-C 2.0` | Yes | `USB-C` strain-relieved | `1.00 m` | `5 V` iso, `2 Mbps` |
| `W-11` | `3×` UVC Cams → Powered USB-3 Hub | `3×` USB-A/C pinned `/dev/v4l/by-path/` | Yes | USB-A / USB-C | `1.20 m` | USB 3.0 `< 120 Mbps` |

---

## 7. Reproduce & Verify Locally

```sh
python cad/tx101_bench_deployment_kit.py --out /tmp/tx101_bench_kit_out
python cad/tx101_pivot_dust_boots.py --out /tmp/tx101_boots_out
pytest -v software/test_tx101_bench_deployment_e2e.py
```

- **Bench Deployment CAD Generator:** [`../cad/tx101_bench_deployment_kit.py`](../cad/tx101_bench_deployment_kit.py) (`66` valid solids, exports STEP/STLs to `/tmp`)
- **Soup-to-Nuts JSON Manifest (`v2-audited`):** [`tx101_soup_to_nuts_manifest.json`](tx101_soup_to_nuts_manifest.json)
- **End-to-End MuJoCo + Adversarial CI `pytest` Suite (`13/13` in file, `137 passed` repo-wide):** [`../software/test_tx101_bench_deployment_e2e.py`](../software/test_tx101_bench_deployment_e2e.py)
- **Open Physical Gates Before Cutting Metal:** **`G2–G15` remain OPEN** (vendor motor/brake bench freeze, custom `DRV8873` PCB thermal proof, oscilloscope `G15` regen trace, `G9` compliant impact test, `G11` dead-weight calibration, and `72–168 h` endurance soak).
