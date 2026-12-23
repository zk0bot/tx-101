#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Read-only guest reproducibility verifier for TX-101 RC2.

Runs integrity and MuJoCo 4.2.0 checks inside a temporary directory so the
repository checkout stays completely clean.

Usage:
    python3 simulation/verify_repro.py --manifest-only   # stdlib only
    python  simulation/verify_repro.py                   # fast check (< 30 s)
    python  simulation/verify_repro.py --full            # full RC2 suite
"""
from __future__ import annotations

import argparse
import glob
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
SIM_DIR = REPO_ROOT / "simulation"
CHECKPOINT_PATH = REPO_ROOT / "CHECKPOINT.md"
EXPECTED_MUJOCO = "4.2.0"
MANIFEST_RE = re.compile(r"^([0-9a-f]{64})  (.+)$")
KNOWN_EXCLUDED_DEPENDENCY_SCRIPTS = {
    "simulation/spot_t3t5.py": (
        "references pre-RC2 helper ../mujoco_v3/run_exam.py "
        "(excluded per PROVENANCE.md §2); certified output "
        "simulation/spot_t3t5_results.json is hash-verified."
    ),
    "simulation/gen_rc2_xml.py": (
        "references pre-RC2 baseline ../mujoco_assembly/assembly_model.xml "
        "(excluded per PROVENANCE.md §2); all 12 generated model_*.xml files "
        "are shipped and load-verified."
    ),
}


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def parse_checkpoint(path: Path) -> list[tuple[str, str]]:
    entries: list[tuple[str, str]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        m = MANIFEST_RE.match(line)
        if m:
            entries.append((m.group(1), m.group(2)))
    return entries


def check_manifest() -> tuple[bool, str]:
    if not CHECKPOINT_PATH.exists():
        return False, "CHECKPOINT.md not found"
    entries = parse_checkpoint(CHECKPOINT_PATH)
    if not entries:
        return False, "no SHA-256 entries found in CHECKPOINT.md"

    mismatches: list[str] = []
    for expected_hash, rel_path in entries:
        target = REPO_ROOT / rel_path
        if not target.is_file():
            mismatches.append(f"missing: {rel_path}")
            continue
        actual_hash = sha256_file(target)
        if actual_hash != expected_hash:
            mismatches.append(
                f"mismatch: {rel_path} (expected {expected_hash[:12]}..., got {actual_hash[:12]}...)"
            )

    if mismatches:
        return False, f"{len(mismatches)}/{len(entries)} failed: " + "; ".join(mismatches[:5])
    return True, f"{len(entries)}/{len(entries)} SHA-256 entries verified"


def compare_values(
    expected: Any,
    actual: Any,
    tol: float,
    path: str = "$",
    diffs: list[str] | None = None,
) -> list[str]:
    if diffs is None:
        diffs = []
    if len(diffs) >= 10:
        return diffs
    if isinstance(expected, bool) or isinstance(actual, bool):
        if expected != actual:
            diffs.append(f"{path}: expected {expected!r}, got {actual!r}")
    elif isinstance(expected, (int, float)) and isinstance(actual, (int, float)):
        if math.isnan(expected) and math.isnan(actual):
            return diffs
        if abs(float(expected) - float(actual)) > tol:
            diffs.append(f"{path}: expected {expected!r}, got {actual!r} (tol={tol})")
    elif isinstance(expected, dict) and isinstance(actual, dict):
        if set(expected.keys()) != set(actual.keys()):
            missing = sorted(set(expected.keys()) - set(actual.keys()))
            extra = sorted(set(actual.keys()) - set(expected.keys()))
            diffs.append(f"{path}: keys differ (missing={missing[:5]}, extra={extra[:5]})")
            return diffs
        for k in expected:
            compare_values(expected[k], actual[k], tol, f"{path}.{k}", diffs)
    elif isinstance(expected, list) and isinstance(actual, list):
        if len(expected) != len(actual):
            diffs.append(f"{path}: len {len(expected)} != {len(actual)}")
            return diffs
        for i, (e_item, a_item) in enumerate(zip(expected, actual)):
            compare_values(e_item, a_item, tol, f"{path}[{i}]", diffs)
    elif expected != actual:
        diffs.append(f"{path}: expected {expected!r}, got {actual!r}")
    return diffs


def check_mujoco_version() -> tuple[bool, str, Any]:
    try:
        import mujoco  # type: ignore[import-not-found]
    except ImportError:
        return (
            False,
            f'mujoco is not installed; run: pip install "mujoco=={EXPECTED_MUJOCO}" numpy',
            None,
        )
    ver = str(mujoco.__version__)
    if ver != EXPECTED_MUJOCO:
        return (
            False,
            f'found mujoco {ver}, expected exact "{EXPECTED_MUJOCO}" for certified RC2 parity',
            mujoco,
        )
    return True, f"MuJoCo {ver}", mujoco


def check_xml_models(mujoco: Any) -> tuple[bool, str]:
    xmls = sorted(glob.glob(str(SIM_DIR / "model_*.xml")))
    if len(xmls) != 12:
        return False, f"expected 12 simulation/model_*.xml files, found {len(xmls)}"
    failures: list[str] = []
    for xml_path in xmls:
        try:
            m = mujoco.MjModel.from_xml_path(xml_path)
            if (m.nq, m.nv, m.nu, m.ngeom) != (14, 13, 6, 30):
                failures.append(
                    f"{Path(xml_path).name}: unexpected dims ({m.nq}, {m.nv}, {m.nu}, {m.ngeom})"
                )
        except Exception as exc:  # pragma: no cover - diagnostic path
            failures.append(f"{Path(xml_path).name}: {exc}")
    if failures:
        return False, "; ".join(failures[:5])
    return True, "12/12 RC2 XML models loaded (nq=14, nv=13, nu=6, ngeom=30)"


def run_in_temp(cmd: list[str], cwd: Path, env: dict[str, str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(cmd, cwd=str(cwd), env=env, capture_output=True, text=True)


def check_task_runs(full: bool) -> tuple[bool, str]:
    env = os.environ.copy()
    env.setdefault("MUJOCO_GL", "osmesa")
    with tempfile.TemporaryDirectory(prefix="tx101_verify_") as tmp:
        tmp_sim = Path(tmp) / "simulation"
        shutil.copytree(SIM_DIR, tmp_sim)

        if not full:
            proc = run_in_temp(
                [sys.executable, "run_rc2_task.py", "A", "mu1p2"], tmp_sim, env
            )
            if proc.returncode != 0:
                return False, f"run_rc2_task.py A mu1p2 exited {proc.returncode}: {proc.stderr.strip()[:240]}"
            expected = json.loads((SIM_DIR / "results_A_mu1p2.json").read_text(encoding="utf-8"))
            actual = json.loads((tmp_sim / "results_A_mu1p2.json").read_text(encoding="utf-8"))
            if not actual.get("overall_pass") or not actual.get("strict_variants_pass"):
                return False, "A mu1p2 did not pass all primary + strict criteria"
            diffs = compare_values(expected, actual, tol=1e-9)
            if diffs:
                return False, "A mu1p2 JSON diff: " + "; ".join(diffs[:5])
            return True, "run_rc2_task.py A mu1p2 matches certified JSON (tol=1e-9, 5/5 + 4 strict PASS)"

        # Full mode: mu calibration + all 6 branch/mu task runs + merge + tactile battery
        proc_mu = run_in_temp([sys.executable, "mu_calibration.py"], tmp_sim, env)
        if proc_mu.returncode != 0:
            return False, f"mu_calibration.py exited {proc_mu.returncode}: {proc_mu.stderr.strip()[:240]}"
        exp_mu = json.loads((SIM_DIR / "mu_calibration.json").read_text(encoding="utf-8"))
        act_mu = json.loads((tmp_sim / "mu_calibration.json").read_text(encoding="utf-8"))
        mu_diffs = compare_values(exp_mu, act_mu, tol=1e-6)
        if mu_diffs:
            return False, "mu_calibration.json diff: " + "; ".join(mu_diffs[:5])

        proc_task = run_in_temp([sys.executable, "run_rc2_task.py"], tmp_sim, env)
        if proc_task.returncode != 0:
            return False, f"run_rc2_task.py exited {proc_task.returncode}: {proc_task.stderr.strip()[:240]}"
        exp_br = json.loads((SIM_DIR / "branch_results.json").read_text(encoding="utf-8"))
        act_br = json.loads((tmp_sim / "branch_results.json").read_text(encoding="utf-8"))
        br_diffs = compare_values(exp_br, act_br, tol=1e-9)
        if br_diffs:
            return False, "branch_results.json diff: " + "; ".join(br_diffs[:5])

        proc_tac = run_in_temp([sys.executable, "tactile_battery_rc2.py"], tmp_sim, env)
        if proc_tac.returncode != 0:
            return False, f"tactile_battery_rc2.py exited {proc_tac.returncode}: {proc_tac.stderr.strip()[:240]}"
        exp_tac = json.loads((SIM_DIR / "tactile_rc2_results.json").read_text(encoding="utf-8"))
        act_tac = json.loads((tmp_sim / "tactile_rc2_results.json").read_text(encoding="utf-8"))
        tac_diffs = compare_values(exp_tac, act_tac, tol=1e-6)
        if tac_diffs:
            return False, "tactile_rc2_results.json diff: " + "; ".join(tac_diffs[:5])

        return (
            True,
            "mu_calibration + 6/6 task runs (branch_results.json) + 792-trial tactile battery match certified JSONs",
        )


def print_row(status: str, check: str, detail: str) -> None:
    print(f"[{status:4s}] {check:<24s} {detail}")


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify TX-101 RC2 reproducibility (read-only).")
    group = parser.add_mutually_exclusive_group()
    group.add_argument(
        "--manifest-only",
        action="store_true",
        help="Verify CHECKPOINT.md SHA-256 hashes only (Python stdlib only).",
    )
    group.add_argument(
        "--full",
        action="store_true",
        help="Run mu calibration, all 6 task runs, and the 792-trial tactile battery.",
    )
    args = parser.parse_args()

    all_ok = True
    ok, msg = check_manifest()
    print_row("PASS" if ok else "FAIL", "CHECKPOINT.md", msg)
    all_ok = all_ok and ok

    if args.manifest_only:
        return 0 if all_ok else 1

    ok, msg, mujoco = check_mujoco_version()
    print_row("PASS" if ok else "FAIL", "MuJoCo version", msg)
    all_ok = all_ok and ok
    if not ok:
        return 1

    ok, msg = check_xml_models(mujoco)
    print_row("PASS" if ok else "FAIL", "RC2 XML models", msg)
    all_ok = all_ok and ok

    label = "Full RC2 sim suite" if args.full else "Task run (A mu1p2)"
    ok, msg = check_task_runs(full=args.full)
    print_row("PASS" if ok else "FAIL", label, msg)
    all_ok = all_ok and ok

    for script, note in KNOWN_EXCLUDED_DEPENDENCY_SCRIPTS.items():
        print_row("INFO", Path(script).name, note)

    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
