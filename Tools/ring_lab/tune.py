#!/usr/bin/env python3
"""
Tools/ring_lab/tune.py

Dedicated 4-parameter vision tuner for roundabout entry/exit (Section 6).
Strictly fixes all chassis PIDs and searches ONLY the 4 allowed vision parameters:
  1. entry_lead_ms       in [0.0, 120.0]
  2. bezier_handle_ratio in [0.20, 0.45]
  3. ring_lookahead_px   in [75.0, 120.0]
  4. exit_handoff_m      in [0.10, 0.35]

Stage 1: Evaluate default baseline (trial 0) + (trials-1) stratified samples
         on the same balanced dev batch (seed = args.seed).
Stage 2: Expand top 5 candidates on a larger dev batch (seed = args.seed + 10000)
         including non-ring negative checks; NEVER touches holdout seed 81971.
Objective priority:
  1) Zero collisions, near-mouth entries, reverse exits, double laps, false triggers
  2) Balanced left/right and overall pass rate
  3) Min clearance, rejoin heading error, PWM saturation, completion time
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any, Dict, List, Tuple

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))

import run as ring_run  # noqa: E402

PARAM_BOUNDS = {
    "entry_lead_ms": (0.0, 120.0),
    "bezier_handle_ratio": (0.20, 0.45),
    "ring_lookahead_px": (75.0, 120.0),
    "exit_handoff_m": (0.10, 0.35),
}

DEFAULT_PROFILE = {
    "entry_lead_ms": 65.0,
    "bezier_handle_ratio": 0.34,
    "ring_lookahead_px": 95.0,
    "exit_handoff_m": 0.20,
}


def build_stage2_dev_cases(cfg: Dict[str, Any], seed: int) -> List[ring_run.CaseSpec]:
    """Expanded balanced dev set (48 ring + 12 negatives), completely disjoint from holdout seed 81971."""
    rng = np.random.default_rng(seed)
    f407_ring_mps = cfg["vehicle_defaults"]["f407_ring_rpm_default"] * ring_run.MPS_PER_RPM
    cases: List[ring_run.CaseSpec] = []
    ring_keys = [
        "ring_right", "ring_left",
        "h21_upper_ring", "h21_upper_ring_left",
        "h21_lower_ring", "h21_lower_ring_left",
    ]
    idx = 0
    for sc_key in ring_keys:
        sc = cfg["scenarios"][sc_key]
        for k in range(8):
            idx += 1
            v = float([0.8, 1.0, 1.2, 1.4, 1.6, 1.1, 1.3, 1.5][k])
            lat = float(rng.uniform(-0.04, 0.04))
            yaw_deg = float(rng.uniform(-10.0, 10.0))
            fps = float([18.0, 30.0, 60.0, 18.0, 30.0, 24.0, 45.0, 18.0][k])
            delay = float(rng.uniform(30.0, 75.0))
            has_drop = (k % 3 == 2)
            d_phase = ["entry", "inside", "exit"][k % 3] if has_drop else "none"
            rid = f"dev2_{sc_key}_{k:02d}"
            cases.append(ring_run.CaseSpec(
                run_id=rid,
                scenario_key=sc_key,
                kind=sc["kind"],
                map_name=sc.get("scenario_name", sc_key),
                mirror_y=sc.get("mirror_y", False),
                is_ring=True,
                side=sc["side"],
                spawn=tuple(sc["spawn"]),
                cruise_mps=v,
                ring_mps=min(v, f407_ring_mps),
                lat_offset_m=round(lat, 4),
                yaw_offset_deg=round(yaw_deg, 2),
                fps=fps,
                delay_ms=round(delay, 1),
                max_sim_s=sc["max_sim_s"],
                dropout_tag=d_phase,
                dropout_time_s=sc["dropout_s"][d_phase] * (1.2 / max(0.6, v)) if has_drop else -1.0,
                dropout_frames=1 if has_drop else 0,
                seed=ring_run._case_seed(seed, rid),
            ))
    neg_keys = list(cfg["negatives"].keys())
    for k in range(12):
        idx += 1
        nk = neg_keys[k % len(neg_keys)]
        nc = cfg["negatives"][nk]
        rid = f"dev2_neg_{nk}_{k:02d}"
        v = float(rng.uniform(0.9, 1.5))
        cases.append(ring_run.CaseSpec(
            run_id=rid,
            scenario_key=nk,
            kind=nc["kind"],
            map_name=nc["scenario_name"],
            mirror_y=False,
            is_ring=False,
            side=0,
            spawn=tuple(nc["spawn"]),
            cruise_mps=round(v, 3),
            ring_mps=round(v, 3),
            lat_offset_m=round(float(rng.uniform(-0.03, 0.03)), 4),
            yaw_offset_deg=round(float(rng.uniform(-8.0, 8.0)), 2),
            fps=float(rng.choice([18.0, 30.0, 60.0])),
            delay_ms=round(float(rng.uniform(35.0, 70.0)), 1),
            max_sim_s=nc["max_sim_s"],
            seed=ring_run._case_seed(seed, rid),
        ))
    return cases


def sample_profiles(trials: int, seed: int) -> List[Dict[str, float]]:
    """Trial 0 is default baseline; remaining trials use Latin-Hypercube sampling in the 4 allowed bounds."""
    profiles = [dict(DEFAULT_PROFILE)]
    n_new = max(0, trials - 1)
    if n_new == 0:
        return profiles
    rng = np.random.default_rng(seed)
    keys = list(PARAM_BOUNDS.keys())
    lhs = np.zeros((n_new, len(keys)), dtype=np.float64)
    for j, k in enumerate(keys):
        lo, hi = PARAM_BOUNDS[k]
        edges = np.linspace(0.0, 1.0, n_new + 1)
        u = rng.uniform(edges[:-1], edges[1:])
        rng.shuffle(u)
        lhs[:, j] = lo + u * (hi - lo)
    for i in range(n_new):
        profiles.append({
            "entry_lead_ms": round(float(lhs[i, 0]), 1),
            "bezier_handle_ratio": round(float(lhs[i, 1]), 3),
            "ring_lookahead_px": round(float(lhs[i, 2]), 1),
            "exit_handoff_m": round(float(lhs[i, 3]), 3),
        })
    return profiles


def score_trial(rows: List[Dict[str, Any]]) -> Dict[str, Any]:
    ring_rows = [r for r in rows if r["is_ring"] and r["start_valid"]]
    left_rows = [r for r in ring_rows if r["side"] == -1]
    right_rows = [r for r in ring_rows if r["side"] == +1]
    neg_rows = [r for r in rows if not r["is_ring"]]

    n = len(ring_rows)
    passed = sum(1 for r in ring_rows if r["passed"])
    l_pass = sum(1 for r in left_rows if r["passed"])
    r_pass = sum(1 for r in right_rows if r["passed"])

    severe = sum(
        1 for r in ring_rows
        if r["reason"] in ("hit_island", "near_mouth", "reverse_exit", "double_lap")
    )
    false_trig = sum(1 for r in neg_rows if r["false_ring_trigger"])
    neg_fail = sum(1 for r in neg_rows if not r["passed"])
    off_road = sum(1 for r in ring_rows if r["reason"] == "off_road")

    pass_rate = passed / n if n else 0.0
    l_rate = l_pass / len(left_rows) if left_rows else 0.0
    r_rate = r_pass / len(right_rows) if right_rows else 0.0
    min_side_rate = min(l_rate, r_rate)

    avg_clr = float(np.mean([r["min_clearance_m"] for r in ring_rows])) if n else 0.0
    avg_hdg = float(np.mean([r["rejoin_heading_err_deg"] for r in ring_rows if r["passed"]])) if passed else 90.0
    avg_sat = float(np.mean([r["pwm_sat_ratio"] for r in ring_rows])) if n else 1.0
    avg_time = float(np.mean([r["sim_time_s"] for r in ring_rows if r["passed"]])) if passed else 30.0

    # Higher rank_tuple is strictly better (prioritizes zero severe errors & false triggers first)
    rank_tuple = (
        -(severe + false_trig),
        -neg_fail,
        round(pass_rate, 4),
        round(min_side_rate, 4),
        -off_road,
        round(avg_clr, 4),
        -round(avg_hdg, 2),
        -round(avg_sat, 4),
        -round(avg_time, 2),
    )
    return {
        "passed": passed,
        "total": n,
        "pass_rate": round(pass_rate, 4),
        "left_passed": l_pass,
        "left_total": len(left_rows),
        "right_passed": r_pass,
        "right_total": len(right_rows),
        "severe_count": severe,
        "false_triggers": false_trig,
        "neg_passed": len(neg_rows) - neg_fail,
        "neg_total": len(neg_rows),
        "avg_min_clearance_m": round(avg_clr, 4),
        "avg_rejoin_heading_err_deg": round(avg_hdg, 2),
        "avg_pwm_sat": round(avg_sat, 4),
        "avg_sim_time_s": round(avg_time, 3),
        "rank_tuple": rank_tuple,
    }


def eval_profile_worker(payload: Dict[str, Any]) -> Dict[str, Any]:
    """Evaluate one complete profile on a fixed case list in a dedicated worker."""
    trial_id: int = payload["trial_id"]
    profile: Dict[str, float] = payload["profile"]
    cases: List[ring_run.CaseSpec] = payload["cases"]
    lab_dir = Path(payload["lab_dir"])
    adapter_path = Path(payload["adapter_path"])
    ctrl_path = Path(payload["ctrl_path"])

    cam = ring_run.CalibratedPvcCamera(315.0, 510.0)
    maps = ring_run.MapCache(lab_dir)
    ctrl = ring_run.ChassisController(ctrl_path)
    adapter = ring_run.VisionAdapterClient(adapter_path)
    rows: List[Dict[str, Any]] = []
    t0 = time.time()
    try:
        for c in cases:
            res = ring_run.run_episode(
                c, adapter, ctrl, cam, maps,
                physics_mode="diff",
                ablation="baseline",
                enable_mpc=True,
                profile=profile,
                record_dir=None,
                write_frame_csv=None,
                use_status_v5=True,
            )
            rows.append(res)
    finally:
        adapter.close()
    metrics = score_trial(rows)
    reasons: Dict[str, int] = {}
    for r in rows:
        if r["is_ring"]:
            reasons[r["reason"]] = reasons.get(r["reason"], 0) + 1
    metrics["reasons"] = reasons
    metrics["trial_id"] = trial_id
    metrics["profile"] = profile
    metrics["elapsed_s"] = round(time.time() - t0, 2)
    return metrics


def main() -> int:
    ap = argparse.ArgumentParser(description="Section 6 4-parameter roundabout vision tuner")
    ap.add_argument("--lab", default="build/pvc-check/vision_track_lab")
    ap.add_argument("--seed", type=int, default=1214)
    ap.add_argument("--trials", type=int, default=32)
    ap.add_argument("--top-k", type=int, default=5)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--out", default="build/ring/tune")
    ap.add_argument("--profiles-out", default="Tools/ring_lab/profiles.json")
    ap.add_argument("--adapter", default="build/ring/bin/adapter")
    ap.add_argument("--controller", default="build/ring/bin/controller.dll")
    args = ap.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    cfg = json.loads((REPO_ROOT / "Tools/ring_lab/cases.json").read_text(encoding="utf-8"))
    lab_dir = (REPO_ROOT / args.lab).resolve()
    adapter_path = (REPO_ROOT / args.adapter).resolve()
    ctrl_path = (REPO_ROOT / args.controller).resolve()

    t_start = time.time()
    profiles = sample_profiles(args.trials, args.seed)
    dev1_cases = ring_run.build_cases("dev", cfg, seed=args.seed, ring_rpm_mode="f407_default")
    print(f"[tune] Stage 1: {len(profiles)} trials x {len(dev1_cases)} dev cases (seed={args.seed}, workers={args.workers})")

    payloads1 = [
        {
            "trial_id": idx,
            "profile": prof,
            "cases": dev1_cases,
            "lab_dir": str(lab_dir),
            "adapter_path": str(adapter_path),
            "ctrl_path": str(ctrl_path),
        }
        for idx, prof in enumerate(profiles)
    ]
    stage1_results: List[Dict[str, Any]] = []
    with ProcessPoolExecutor(max_workers=min(args.workers, len(payloads1))) as ex:
        for res in ex.map(eval_profile_worker, payloads1):
            stage1_results.append(res)
            p = res["profile"]
            print(
                f"  [S1 T{res['trial_id']:02d}] pass={res['passed']}/{res['total']} "
                f"(L={res['left_passed']}/{res['left_total']} R={res['right_passed']}/{res['right_total']}) "
                f"sev={res['severe_count']} clr={res['avg_min_clearance_m']:.4f} "
                f"lead={p['entry_lead_ms']} hr={p['bezier_handle_ratio']} "
                f"la={p['ring_lookahead_px']} ho={p['exit_handoff_m']}"
            )

    stage1_sorted = sorted(stage1_results, key=lambda r: r["rank_tuple"], reverse=True)
    # Always include trial 0 (default baseline) in Stage 2 comparison if not already in top_k
    top_candidates = stage1_sorted[: min(args.top_k, len(stage1_sorted))]
    if all(c["trial_id"] != 0 for c in top_candidates):
        top_candidates.append(stage1_results[0])

    dev2_cases = build_stage2_dev_cases(cfg, seed=args.seed + 10000)
    print(f"[tune] Stage 2: expanding {len(top_candidates)} candidates x {len(dev2_cases)} dev2 cases")
    payloads2 = [
        {
            "trial_id": c["trial_id"],
            "profile": c["profile"],
            "cases": dev2_cases,
            "lab_dir": str(lab_dir),
            "adapter_path": str(adapter_path),
            "ctrl_path": str(ctrl_path),
        }
        for c in top_candidates
    ]
    stage2_results: List[Dict[str, Any]] = []
    with ProcessPoolExecutor(max_workers=min(args.workers, len(payloads2))) as ex:
        for res in ex.map(eval_profile_worker, payloads2):
            stage2_results.append(res)
            p = res["profile"]
            print(
                f"  [S2 T{res['trial_id']:02d}] pass={res['passed']}/{res['total']} "
                f"(L={res['left_passed']}/{res['left_total']} R={res['right_passed']}/{res['right_total']}) "
                f"neg={res['neg_passed']}/{res['neg_total']} sev={res['severe_count']} "
                f"clr={res['avg_min_clearance_m']:.4f} hdg={res['avg_rejoin_heading_err_deg']:.2f} "
                f"params={p}"
            )

    stage2_sorted = sorted(stage2_results, key=lambda r: r["rank_tuple"], reverse=True)
    winner = stage2_sorted[0]
    default_s2 = next((r for r in stage2_results if r["trial_id"] == 0), stage1_results[0])

    frozen = {
        "version": 1,
        "seed": args.seed,
        "selected_trial": winner["trial_id"],
        "entry_lead_ms": winner["profile"]["entry_lead_ms"],
        "bezier_handle_ratio": winner["profile"]["bezier_handle_ratio"],
        "ring_lookahead_px": winner["profile"]["ring_lookahead_px"],
        "exit_handoff_m": winner["profile"]["exit_handoff_m"],
        "lookahead_px": 130.0,
        "stage2_metrics": {k: v for k, v in winner.items() if k != "rank_tuple"},
        "baseline_default_stage2": {k: v for k, v in default_s2.items() if k != "rank_tuple"},
        "note": "Frozen from dev split only; chassis PIDs fixed; never tuned on holdout seed 81971.",
    }
    (out_dir / "frozen.json").write_text(json.dumps(frozen, indent=2, ensure_ascii=False), encoding="utf-8")

    # Write flat CSV log of all Stage 1 trials
    with (out_dir / "trials.csv").open("w", newline="", encoding="utf-8") as f:
        fieldnames = [
            "trial_id", "entry_lead_ms", "bezier_handle_ratio", "ring_lookahead_px", "exit_handoff_m",
            "passed", "total", "pass_rate", "left_passed", "right_passed", "severe_count",
            "avg_min_clearance_m", "avg_rejoin_heading_err_deg", "avg_pwm_sat", "avg_sim_time_s", "reasons",
        ]
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        for r in stage1_results:
            row = {k: r[k] for k in fieldnames if k in r}
            row.update(r["profile"])
            row["reasons"] = json.dumps(r["reasons"])
            w.writerow(row)

    summary = {
        "seed": args.seed,
        "trials": len(profiles),
        "elapsed_s": round(time.time() - t_start, 2),
        "winner": {k: v for k, v in winner.items() if k != "rank_tuple"},
        "default_baseline_s1": {k: v for k, v in stage1_results[0].items() if k != "rank_tuple"},
        "default_baseline_s2": {k: v for k, v in default_s2.items() if k != "rank_tuple"},
        "stage2_top": [{k: v for k, v in r.items() if k != "rank_tuple"} for r in stage2_sorted],
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")

    if args.profiles_out:
        prof_path = (REPO_ROOT / args.profiles_out).resolve()
        prof_path.parent.mkdir(parents=True, exist_ok=True)
        prof_path.write_text(json.dumps(frozen, indent=2, ensure_ascii=False), encoding="utf-8")

    print(f"[tune] DONE in {summary['elapsed_s']}s -> frozen winner T{winner['trial_id']:02d}: {winner['profile']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
