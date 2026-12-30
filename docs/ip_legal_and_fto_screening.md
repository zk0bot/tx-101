# TX-101 — IP, Patent, Licensing & Freedom-to-Operate (FTO) Screening

> **LEGAL DISCLAIMER — NOT LEGAL ADVICE:**
> This document is an **engineering prior-art and IP risk screening record** created to help open-source contributors steer clear of known patent clusters, proprietary trade dress, and license conflicts early in design. It is **NOT** legal advice, **NOT** a formal patent-attorney Freedom-to-Operate (FTO) opinion, and **NOT** a guarantee of non-infringement in any jurisdiction. Anyone selling commercial kits, pre-assembled units, or derivative products **must** obtain independent review from qualified IP and regulatory counsel.

---

## 1. Subsystem Patent & IP Risk Matrix

All patent numbers below reflect publicly indexed USPTO records reviewed during engineering screening (`2026-12-23`). Third-party maintenance-fee summaries can lag or disagree; **always verify live legal status directly in USPTO Patent Center before relying on any lapse or expiration.**

| Subsystem / Gate | Risk Level | Known Patent / IP Landscape | Engineering Action / Design-Around |
|---|---|---|---|
| **`Gp3` / `G11` Vacuum-Potted MEMS Barometer Tactile Pads (`LPS28DFW` + Dragon Skin 10 NV)** | **HIGH** | **`US9625333B2`** (*"Tactile sensor"*, Leif P. Jentoft, Yaroslav Tenzer, Robert D. Howe; President & Fellows of Harvard College; priority Mar 15, 2013; granted Apr 18, 2017 — MEMS pressure transducer encapsulated in elastic material; conflicting third-party maintenance-fee status requires direct USPTO Patent Center check).<br>**`US10488284B2`** (*"Method of making a contact pressure sensor"*, same inventors/Harvard; granted Nov 26, 2019 — manufacturing method of encapsulating/embedding a pressure transducer in elastic material; active term ~2034 unless lapsed/disclaimed).<br>**`US11137311B2`** (*"Sensing devices and methods of use"*, Georgia Tech Research Corp — MEMS barometer + elastomer cover + deformable cavity).<br>**`US9080918B2`** (*"Compliant tactile sensor with fluid-filled, sponge-like material"*, SynTouch, LLC; active to Jan 10, 2034 — fluid-filled sponge/bladder tactile sensors). | **Keep potted `LPS28DFW` strictly labeled `EXPERIMENTAL_RESEARCH_ONLY_PENDING_FTO_COUNSEL`.** Default commercial-safe path is **`G11-FTO`**: **foil strain-gauge flexure** on the **`6061-T6`** finger beam (`FoS = 9.10×`, 1938 Simmons/Ruge expired prior art) **or polymer thick-film FSR pad** (1970s–1980s prior art) paired with a **passive, unpotted Dragon Skin 10 NV 4-corner waffle grip pad** (elastomer is purely a friction surface, *not* a pressure-transmitting medium over a barometer) + piezo disc contact trigger. `SoftCloseStateMachine` already consumes `force_n` in Newtons with zero API changes. Avoid fluid-filled sponge/bladder pads entirely. |
| **`B6` Modular `18–20 V` Tool-Battery UPS Dock (`cad/tx101_b6_battery_dock.py`)** | **MEDIUM** | Major power-tool OEMs actively protect proprietary slide-rail latches, terminal layouts (utility patents), battery housing contours (design patents), and brand names/color schemes (trademarks/trade dress). Direct 2-pin passive adapters can also bypass OEM pack temperature/low-voltage protection, creating fire/product-liability risk. | **Never commit proprietary OEM slide-rail, latch, contour, logo, or color trade dress into this repo.** Keep `b6_tool_battery_shoe_fdm` strictly as a **generic blank mounting carrier with standard `XT60` pigtail** plus mandatory external BMS / low-voltage cutoff (`LVC`). Recommend open standard `18–24 V` `XT60` packs (e.g., BMS-protected LiFePO4 packs) or user-sourced third-party adapters with nominative-use-only phrasing. |
| **`D3` Coaxial Dual-Belt Base-Mounted Shoulder/Elbow Drivetrain** | **LOW** | Foundational dual-motor base-mounted belt/coaxial arm architectures date to the 1980s–1990s (expired 20-year utility terms). Active modern patents target specialized *floating/auto-tensioning multi-axis* mechanisms, vacuum-sealed magnetic coaxial drives, and compound planetary-belt hybrids. | Keep TX-101 on the **plain manual locked jackscrew idler slot** and standard open `HTD-3M` timing belts. Do **not** add spring-loaded auto-tensioners or proprietary magnetic/sealed coaxial transmissions. |
| **`G15` Active Regenerative Brake Chopper + Bulk Bank + TVS** | **LOW** | Textbook 1970s–1990s power-electronics prior art (comparator/MOSFET dump resistor, electrolytic bulk bank, unidirectional TVS clamp). | Stay on standard off-the-shelf `DRV8873HPWPRQ1`, `HS25` `3.3 Ω` resistor, and `SMCJ26A` TVS reference topology. |
| **`G6` Sheet-Metal Frame (`6061-T6` flat + `5052-H32` bent U-channels + M3 witness holes)** | **LOW** | Standard laser-cut / press-brake sheet-metal fabrication, tab-and-slot joinery, and pin/hex-key alignment holes (long-standing public-domain manufacturing practice). | Maintain clean parametric `build123d` source files authored independently in-repo. |
| **`G9` / `G12` Clip-On Hollow-Bulb EPDM Edge Trim (`cad/tx101_epdm_bumpers.py`)** | **LOW** | Commodity industrial edge-trim extrusion geometry. | Specify standard generic edge-trim dimensions (`0.100"` / `0.187"` grip, `10 mm` hollow bulb); verify `G9` compliance physically without referencing proprietary bumper SKUs. |
| **`G7` Planar IK, Current Clamping, Stall Timeout & LeRobot v3 Adapter** | **LOW** | Textbook closed-form planar kinematics, `I·Kt` torque clamping, thermal derating, stall timeouts, and permissive Apache-2.0 software stack. | Keep clean-room permissive code with explicit SPDX headers (`Apache-2.0`). |
| **`Rev 3` `J6-LS` Opposed `LH/RH Tr8×8` Lead-Screw Gripper + `LM5UU` + `AS5600/MT6701` Hall** | **LOW** | Commodity ISO trapezoidal power screw (`Tr8×8`, DIN 103), `POM/Delrin` nut, `LM5UU` linear bushings, and standard magnetic angle sensors (`AS5600`/`MT6701` multi-sourced). | Zero proprietary flexure-cam or sealed-drive patents; dual-source `Tr8×8` + `POM` nuts + `AS5600`/`MT6701` across generic hardware suppliers. |
| **`Rev 3` Barbed Snap-In `TPU` `F2` Belt-Service Plug & Bent `5052-H32` Turret U-Yoke** | **LOW** | Standard elastomeric barbed plug and `r_in = 1T (3.18 mm)` press-brake sheet-metal bend (`K-factor ≈ 0.38–0.42`, generic EU/US DXF bend-table spec — not tied to any single fabricator). | Publish generic material/thickness/K-factor DXF bend notes so both US and EU laser-bend shops reproduce identically. |
| **Sole-Source Electronic Component Watch (`AMT21`, `DRV8873HPWPRQ1`, `LDT0-028K`)** | **LOW IP / MED SUPPLY** | Not a patent barrier, but single-vendor IC/sensor allocation can stall solo founders. | Document pin/function alternates where feasible: `AS5048A`/`MT6701` (SPI/I2C) alt to `AMT21` (with adapter bracket); hardware-pin `DRV8243H-Q1` (#3 backup only — `DRV8874` and SPI `DRV8243SQDGQRQ1` remain banned!); piezo disc (`27 mm` brass disc) alt to `LDT0-028K`. |

---

## 2. Open-Source Licensing, Patent Grant & Dependency Hygiene

- **Current repository license (`LICENSE`):** **`Apache-2.0`**, which provides:
  - Explicit **Section 3 patent license grant** covering contributor patent claims necessarily infringed by their contributions.
  - **Defensive patent termination clause** if a licensee initiates patent litigation alleging infringement by the work.
  - **Section 6 trademark exclusion** (no implied trademark rights granted).
- **Recommended maintainer evaluation (hardware dual-license):** Consider dual-licensing `cad/` and future KiCad hardware schematics under **`CERN-OHL-P v2` (Permissive)** alongside `Apache-2.0`. `CERN-OHL-P v2` is OSI-approved, OSHWA-compliant, and defines physical hardware concepts (*Product*, *Make*, *Available Components*) explicitly while retaining an equivalent permissive patent grant and termination clause. *(Decision reserved for repository maintainers — root `LICENSE` is unchanged in this draft PR.)*
- **Build-time vs. distributed dependency hygiene:**
  - Zero `GPL`/`AGPL` runtime code or firmware is included in `zk0bot/tx-101`.
  - `cadquery-ocp` (`LGPL-2.1`) is used strictly as a build-time CAD kernel; generated neutral geometry (`.STEP`, `.STL`, `.DXF`) carries no copyleft obligations.
  - Optional copyleft desktop CLI tools (`FreeCAD`, `KiCad`, `Gmsh`, `CalculiX`, `OpenSCAD`, `Blender`) are external user-installed processes, never bundled.
  - Zero proprietary vendor SDK blobs or copyrighted PDF datasheets are committed to git.

---

## 3. Trademarks, Naming & Regulatory / Product-Liability Hygiene

- **Project name (`"TX-101"` / `"TX101"`):** Preliminary USPTO public-record screening shows no major conflicting robotics brand (existing references are predominantly unrelated industrial relays, AV transmitters, inverters, or pharma candidates). Formal **Class 7 / Class 9 trademark clearance** is still recommended before any commercial launch or kit branding.
- **Third-party trademark discipline:**
  - Use **"Autonomous Personal Robots"** / **"Personal Autonomous Robot"** — **never** borrow third-party trademarked driver-assistance or autonomy abbreviations.
  - Use nominative compatibility phrasing only if referencing third-party ecosystems; never imply OEM endorsement or use OEM logos/trade dress.
- **Experimental Hardware / Safety Regulatory Disclaimer:**
  - TX-101 is **experimental open-source research hardware**, provided **"AS IS"** without warranty under `Apache-2.0` (Sections 7–8).
  - It is **NOT** certified under **ISO 10218**, **ISO/TS 15066**, **FCC Part 15**, **CE**, or **UL**. Passing simulation screenings (`sim-validated`) does **not** certify human-safe operation.
  - Commercial kit sellers or integrators carry independent obligations for electrical safety, EMC, battery transport (UN 38.3), machinery directives, and product-liability insurance.

---

## 4. Mandatory PR / Contributor IP Gate (`G0-IP`)

Before merging any new hardware, CAD, sensor, or firmware pull request into `main`:

1. **Active-patent screen:** Does the PR introduce a tactile, actuation, sensing, or control mechanism covered by an active patent family (e.g., encapsulated MEMS barometer pads, fluid-filled tactile bladders, proprietary auto-tensioning)? If yes, document the design-around or gate behind `EXPERIMENTAL_RESEARCH_ONLY_PENDING_FTO_COUNSEL`.
2. **OEM geometry & trade dress:** Zero reverse-engineered proprietary battery latches, tool-brand contours, vendor logos, or copyrighted reference drawings.
3. **Permissive license cleanliness:** Every source file carries `SPDX-License-Identifier: Apache-2.0` (or compatible MIT/BSD/CC BY 4.0); zero `GPL`/`AGPL` runtime dependencies; zero proprietary blobs or copied datasheets.
4. **Trademark hygiene:** Clean descriptive naming; zero third-party autonomy trademarks or unattributed OEM branding.
5. **Honest safety & certification labels:** Preserve `sim-validated screening only` vs. `real-validated` tags; never imply ISO/FCC/CE/UL certification.
6. **Public repo hygiene:** Zero internal hostnames, private file paths, or internal agent identifiers in committed diffs.
