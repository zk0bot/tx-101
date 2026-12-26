# SPDX-License-Identifier: Apache-2.0
"""B6 full-station battery runtime & brake-economizer power budget screening.

Pure Python stdlib (zero third-party runtime deps). Every anchor traces
verbatim to `DESIGN.md` (§4, §8) and `BOM.md` (`129.6 Wh` post-boost usable
pack, `22.99 W` base-loads-only -> `5.64 h` upper bound, `3.7-5.2 h` planning
band, `15 W` Jetson Orin Nano Super). Unfrozen per-line draws (brake coils,
arm motion, J4 hold) are explicit parametric screening inputs — zero invented
SKUs or prices.

SIM_SCREENING_ONLY: per-line budget closes when G2, G13, and G15 freeze.

Usage:
    python software/tx101_power_budget.py
"""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass

# --- Grounded DESIGN.md §4 / BOM.md anchors ---
USABLE_ENERGY_WH = 129.6        # 144 Wh nominal class x 0.90 boost efficiency
BOOST_EFFICIENCY = 0.90
BASE_LOADS_ONLY_W = 22.99       # Yields exact 5.64 h upper bound in DESIGN.md §4
JETSON_ORIN_NANO_W = 15.0       # BOM.md line 66
NON_COMPUTE_BASE_W = BASE_LOADS_ONLY_W - JETSON_ORIN_NANO_W  # 7.99 W lumped base remainder

PLANNING_RUNTIME_NOM_H = 4.3
PLANNING_RUNTIME_LOW_H = 3.7
PLANNING_RUNTIME_HIGH_H = 5.2

# Grounded G11-FTO bridge power (docs/g11_fto_signal_chain_notes.md: 5 V, 1,000 ohm vs 350 ohm)
G11_FTO_EXCITATION_V = 5.0
G11_FTO_BRIDGE_1000_W = 2.0 * (G11_FTO_EXCITATION_V ** 2) / 1000.0  # 2 fingers x 25 mW = 0.050 W
G11_FTO_BRIDGE_350_W = 2.0 * (G11_FTO_EXCITATION_V ** 2) / 350.0    # 2 fingers x 71.4 mW = 0.143 W


@dataclass(frozen=True)
class PowerScenario:
    name: str
    brake_coil_each_w: float        # 4-8 W generic 24 V spring-applied class (G2 OPEN)
    brake_hold_duty_frac: float     # 1.00 = full DC; 0.25-0.50 = economized PWM (G2 datasheet required)
    arm_motion_avg_w: float         # Average J1-J6 mechanical/driver losses during duty cycle
    j4_hold_extra_w: float          # Extra J4 winding/driver hold draw (G13 OPEN)
    tactile_bridge_w: float = G11_FTO_BRIDGE_1000_W
    n_brakes: int = 2
    base_loads_w: float = BASE_LOADS_ONLY_W


@dataclass(frozen=True)
class PowerBudgetResult:
    name: str
    base_loads_w: float
    brakes_total_w: float
    arm_motion_avg_w: float
    j4_hold_extra_w: float
    tactile_bridge_w: float
    total_avg_w: float
    runtime_h: float
    in_planning_band: bool
    delta_vs_base_bound_h: float
    packs_for_8h_shift: int


def evaluate_power_scenario(sc: PowerScenario) -> PowerBudgetResult:
    if not (0.0 <= sc.brake_hold_duty_frac <= 1.0):
        raise ValueError("brake_hold_duty_frac must be in [0, 1]")
    brakes_w = sc.n_brakes * sc.brake_coil_each_w * sc.brake_hold_duty_frac
    total_w = sc.base_loads_w + brakes_w + sc.arm_motion_avg_w + sc.j4_hold_extra_w + sc.tactile_bridge_w
    runtime_h = USABLE_ENERGY_WH / total_w
    base_h = USABLE_ENERGY_WH / BASE_LOADS_ONLY_W
    # Ceiling integer packs needed for an 8-hour shift using hot-swap B6 keep-alive OR-ing
    packs_8h = int(-(-8.0 // runtime_h))
    return PowerBudgetResult(
        name=sc.name,
        base_loads_w=round(sc.base_loads_w, 3),
        brakes_total_w=round(brakes_w, 3),
        arm_motion_avg_w=round(sc.arm_motion_avg_w, 3),
        j4_hold_extra_w=round(sc.j4_hold_extra_w, 3),
        tactile_bridge_w=round(sc.tactile_bridge_w, 4),
        total_avg_w=round(total_w, 3),
        runtime_h=round(runtime_h, 2),
        in_planning_band=PLANNING_RUNTIME_LOW_H <= runtime_h <= PLANNING_RUNTIME_HIGH_H,
        delta_vs_base_bound_h=round(runtime_h - base_h, 2),
        packs_for_8h_shift=packs_8h,
    )


DEFAULT_SCENARIOS: tuple[PowerScenario, ...] = (
    PowerScenario("base_loads_only_anchor", 0.0, 0.0, 0.0, 0.0, tactile_bridge_w=0.0),
    PowerScenario("light_economized_4w_25pct", 4.0, 0.25, 2.0, 0.5),
    PowerScenario("nominal_economized_6w_50pct", 6.0, 0.50, 4.0, 1.0),
    PowerScenario("nominal_full_dc_6w", 6.0, 1.00, 4.0, 1.0),
    PowerScenario("heavy_full_dc_8w", 8.0, 1.00, 8.0, 2.0),
    PowerScenario("heavy_economized_8w_35pct", 8.0, 0.35, 8.0, 2.0),
)


def run_power_budget() -> dict:
    results = [evaluate_power_scenario(sc) for sc in DEFAULT_SCENARIOS]
    by_name = {r.name: r for r in results}
    econ_gain_nom_h = round(
        by_name["nominal_economized_6w_50pct"].runtime_h - by_name["nominal_full_dc_6w"].runtime_h, 2
    )
    econ_gain_heavy_h = round(
        by_name["heavy_economized_8w_35pct"].runtime_h - by_name["heavy_full_dc_8w"].runtime_h, 2
    )
    return {
        "note": "SIM_SCREENING_ONLY — per-line B6 budget remains OPEN until G2, G13, and G15 freeze. Zero invented SKUs/prices.",
        "anchors": {
            "usable_energy_wh": USABLE_ENERGY_WH,
            "boost_efficiency": BOOST_EFFICIENCY,
            "base_loads_only_w": BASE_LOADS_ONLY_W,
            "jetson_orin_nano_w": JETSON_ORIN_NANO_W,
            "non_compute_base_w": round(NON_COMPUTE_BASE_W, 2),
            "planning_runtime_band_h": [PLANNING_RUNTIME_LOW_H, PLANNING_RUNTIME_HIGH_H],
            "planning_runtime_nom_h": PLANNING_RUNTIME_NOM_H,
            "g11_fto_1000ohm_vs_350ohm_saved_w": round(G11_FTO_BRIDGE_350_W - G11_FTO_BRIDGE_1000_W, 4),
        },
        "economizer_gain_h": {
            "nominal_6w_50pct_vs_full_dc": econ_gain_nom_h,
            "heavy_8w_35pct_vs_full_dc": econ_gain_heavy_h,
        },
        "scenarios": [asdict(r) for r in results],
    }


def main() -> int:
    print(json.dumps(run_power_budget(), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
