#!/usr/bin/env python3
"""Compare pre-fix baseline audit runs against post-fix v0.2.0 multi-run Gazebo Harmonic audits.

Reads `data/audits/*/` using stdlib (csv, gzip, json) + NumPy + Matplotlib (no pandas required).
Writes:
  - `data/audits/comparison_summary.json`
  - `media/baseline_vs_v020_comparison.png`
  - `media/v020_5run_benchmark.png`
  - `media/v020_joint_and_conveyor.png`
"""
from __future__ import annotations

import csv
import gzip
import json
import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Tuple

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches

JOINTS_ARM = ("joint_1", "joint_2", "joint_3", "joint_4")
JOINTS_ALL = ("joint_1", "joint_2", "joint_3", "joint_4", "finger_left_joint", "finger_right_joint")
STAGES = (
    "Approach",
    "Attach Wait",
    "Close & Check",
    "Lift",
    "Transport",
    "Bucket Settle",
    "Release & Open",
    "Retract & Return",
)


def read_csv_rows(path: Path) -> List[Dict[str, str]]:
    if path.suffix == ".gz":
        with gzip.open(path, "rt", encoding="utf-8", newline="") as fh:
            return list(csv.DictReader(fh))
    with path.open("r", encoding="utf-8", newline="") as fh:
        return list(csv.DictReader(fh))


def load_run(rdir: Path) -> Dict[str, Any]:
    summary = json.loads((rdir / "run_summary.json").read_text(encoding="utf-8"))
    gt_path = rdir / "ground_truth_validation.json"
    gt = json.loads(gt_path.read_text(encoding="utf-8")) if gt_path.exists() else None
    phase_rows = read_csv_rows(rdir / "phase_events.csv")
    mt_path = rdir / ("motion_tracking.csv.gz" if (rdir / "motion_tracking.csv.gz").exists() else "motion_tracking.csv")
    mt_rows = read_csv_rows(mt_path)
    cp_path = rdir / (
        "conveyor_path_commands.csv.gz" if (rdir / "conveyor_path_commands.csv.gz").exists() else "conveyor_path_commands.csv"
    )
    cp_rows = read_csv_rows(cp_path)
    return {
        "dir": rdir,
        "name": rdir.name,
        "summary": summary,
        "gt": gt,
        "phases": phase_rows,
        "motion": mt_rows,
        "conveyor": cp_rows,
    }


def extract_segments_sim(phase_rows: List[Dict[str, str]], use_sim_col: bool = True) -> List[Dict[str, float]]:
    """Extract 8-stage durations per sorted workpiece matched strictly by `part_id`."""
    t_col = "sim_time_s" if use_sim_col else "wall_time_s"
    open_starts: Dict[int, Tuple[int, float]] = {}
    out: List[Dict[str, float]] = []

    for idx, row in enumerate(phase_rows):
        if not row.get("part_id"):
            continue
        pid = int(row["part_id"])
        ph, ev = row["phase"], row["event"]
        t = float(row[t_col])
        if ph == "part" and ev == "target_interception_started":
            open_starts[pid] = (idx, t)
        elif ph == "part" and ev == "sequence_finished" and pid in open_starts:
            s_idx, t0 = open_starts.pop(pid)
            win = phase_rows[s_idx : idx + 1]

            def t_of(p_name: str, e_name: str, default: float) -> float:
                matches = [
                    float(r[t_col])
                    for r in win
                    if r["phase"] == p_name and r["event"] == e_name and (not r["part_id"] or int(r["part_id"]) == pid)
                ]
                return matches[-1] if matches else default

            t_app = t_of("approach_final_descent", "completed", t0)
            t_att = t_of("grasp", "attach_result", t_app)
            t_chk = t_of("grasp", "finger_position_check", t_att)
            # Note: in v0.2.0 close+check happens BEFORE attach_result, so handle both orderings cleanly.
            if t_chk < t_att:
                t_close = t_chk - t_app
                t_attach = t_att - t_chk
                t_after_grasp = t_att
            else:
                t_attach = t_att - t_app
                t_close = t_chk - t_att
                t_after_grasp = t_chk
            t_lft = t_of("lift_clear_of_cradle", "completed", t_after_grasp)
            t_trn = t_of("transport_to_bucket_hover", "completed", t_lft)
            t_drp = t_of("bucket", "drop_pose_arrival_check", t_trn)
            t_rel = t_of("release", "detach_result", t_drp)
            out.append({
                "part_id": float(pid),
                "Approach": max(0.0, t_app - t0),
                "Attach Wait": max(0.0, t_attach),
                "Close & Check": max(0.0, t_close),
                "Lift": max(0.0, t_lft - t_after_grasp),
                "Transport": max(0.0, t_trn - t_lft),
                "Bucket Settle": max(0.0, t_drp - t_trn),
                "Release & Open": max(0.0, t_rel - t_drp),
                "Retract & Return": max(0.0, t - t_rel),
                "Total": max(0.0, t - t0),
            })
    return out


def compute_run_metrics(run: Dict[str, Any], is_baseline: bool) -> Dict[str, Any]:
    s = run["summary"]
    ph = run["phases"]
    mt = run["motion"]
    gt = run["gt"]

    # Vision coverage & colour agreement
    cam_ok = 0
    fb = 0
    color_agree = 0
    upright_cam = 0
    for row in ph:
        if row["phase"] == "vision" and row["event"] == "classification":
            d = json.loads(row["details"])
            if d.get("camera_detection_available"):
                cam_ok += 1
                if d.get("detected_color") == d.get("expected_color"):
                    color_agree += 1
                if d.get("pose_state") == "Upright":
                    upright_cam += 1
            else:
                fb += 1

    # Explicit attach & detach latencies (sim seconds)
    att_lats, det_lats = [], []
    att_req: Dict[int, float] = {}
    det_req: Dict[int, float] = {}
    for row in ph:
        if not row.get("part_id"):
            continue
        pid = int(row["part_id"])
        t = float(row["sim_time_s"])
        d = json.loads(row["details"])
        if row["phase"] == "grasp" and row["event"] == "attach_requested":
            att_req[pid] = t
        elif row["phase"] == "grasp" and row["event"] == "attach_result":
            if "latency_sim_s" in d:
                att_lats.append(float(d["latency_sim_s"]))
            elif pid in att_req:
                att_lats.append(max(0.0, t - att_req.pop(pid)))
        elif row["phase"] == "release" and row["event"] == "detach_requested":
            det_req[pid] = t
        elif row["phase"] == "release" and row["event"] == "detach_result":
            if "latency_sim_s" in d:
                det_lats.append(float(d["latency_sim_s"]))
            elif pid in det_req:
                det_lats.append(max(0.0, t - det_req.pop(pid)))

    # RMS tracking errors across motion samples
    rms: Dict[str, float] = {}
    for j in JOINTS_ALL:
        errs = np.array([float(r[f"error_{j}"]) for r in mt], dtype=float)
        rms[j] = float(np.sqrt(np.mean(errs**2))) if len(errs) else 0.0

    # Target cycle times (sim_time_s for v0.2.0, time_s for baseline where RTF ~ 1.0)
    per_part_sim: Dict[int, float] = {}
    for r in s["part_results"]:
        pid = int(r["id"])
        if r.get("outcome") == "RELEASE_CONFIRMED_AND_ARM_SETTLED":
            per_part_sim[pid] = float(r.get("sim_time_s", r.get("time_s", 0.0)))

    segs = extract_segments_sim(ph, use_sim_col=True)
    stage_means = {k: float(np.mean([sg[k] for sg in segs])) if segs else 0.0 for k in STAGES}

    red_ok = sum(1 for r in s["part_results"] if r["action"] == "SORT -> RED" and r["outcome"] == "RELEASE_CONFIRMED_AND_ARM_SETTLED")
    blue_ok = sum(1 for r in s["part_results"] if r["action"] == "SORT -> BLUE" and r["outcome"] == "RELEASE_CONFIRMED_AND_ARM_SETTLED")
    dist_ok = sum(1 for r in s["part_results"] if r["action"] == "SKIP (Random)")

    return {
        "run_id": s["run_id"],
        "is_baseline": is_baseline,
        "wall_elapsed_s": float(s["wall_elapsed_s"]),
        "sim_elapsed_s": float(s["sim_elapsed_s"]),
        "rtf": float(s["sim_elapsed_s"]) / max(float(s["wall_elapsed_s"]), 1e-6),
        "red_sorted": red_ok,
        "blue_sorted": blue_ok,
        "distractors_skipped": dist_ok,
        "cam_detected": cam_ok,
        "cam_fallback": fb,
        "cam_total": cam_ok + fb,
        "cam_pct": 100.0 * cam_ok / max(1, cam_ok + fb),
        "color_precision_pct": 100.0 * color_agree / max(1, cam_ok),
        "upright_pct": 100.0 * upright_cam / max(1, cam_ok),
        "cycle_mean_s": float(np.mean(list(per_part_sim.values()))) if per_part_sim else 0.0,
        "cycle_std_s": float(np.std(list(per_part_sim.values()), ddof=1)) if len(per_part_sim) > 1 else 0.0,
        "per_part_sim_s": per_part_sim,
        "attach_lat_mean_s": float(np.mean(att_lats)) if att_lats else 0.0,
        "detach_lat_mean_s": float(np.mean(det_lats)) if det_lats else 0.0,
        "rms_error": rms,
        "max_abs_error": {j: float(s["max_absolute_tracking_error"].get(j, 0.0)) for j in JOINTS_ALL},
        "stage_means_s": stage_means,
        "gt": gt,
    }


def main() -> int:
    repo_root = Path(__file__).resolve().parent.parent
    audits_dir = repo_root / "data" / "audits"
    media_dir = repo_root / "media"
    media_dir.mkdir(parents=True, exist_ok=True)

    run_dirs = sorted(p for p in audits_dir.iterdir() if p.is_dir() and (p / "run_summary.json").exists())
    baseline_runs = []
    v020_runs = []
    for rd in run_dirs:
        if (rd / "ground_truth_validation.json").exists() or not rd.name.startswith("20261101"):
            v020_runs.append(load_run(rd))
        else:
            baseline_runs.append(load_run(rd))

    if not baseline_runs or not v020_runs:
        print(f"Need both baseline ({len(baseline_runs)}) and v0.2.0 ({len(v020_runs)}) runs in {audits_dir}", file=sys.stderr)
        return 1

    b_metrics = [compute_run_metrics(r, True) for r in baseline_runs]
    v_metrics = [compute_run_metrics(r, False) for r in v020_runs]

    def agg_mean(ms: List[Dict[str, Any]], key: str) -> float:
        return float(np.mean([m[key] for m in ms]))

    def agg_std(ms: List[Dict[str, Any]], key: str) -> float:
        vals = [m[key] for m in ms]
        return float(np.std(vals, ddof=1)) if len(vals) > 1 else 0.0

    # Pool all per-part target cycle times
    b_all_cycles = [t for m in b_metrics for t in m["per_part_sim_s"].values()]
    v_all_cycles = [t for m in v_metrics for t in m["per_part_sim_s"].values()]

    comparison = {
        "baseline_run_count": len(b_metrics),
        "v020_run_count": len(v_metrics),
        "baseline": {
            "runs": [m["run_id"] for m in b_metrics],
            "cycle_mean_s": float(np.mean(b_all_cycles)),
            "cycle_std_s": float(np.std(b_all_cycles, ddof=1)),
            "attach_lat_mean_s": agg_mean(b_metrics, "attach_lat_mean_s"),
            "detach_lat_mean_s": agg_mean(b_metrics, "detach_lat_mean_s"),
            "cam_coverage_pct": agg_mean(b_metrics, "cam_pct"),
            "upright_accuracy_pct": agg_mean(b_metrics, "upright_pct"),
            "rms_error": {j: float(np.mean([m["rms_error"][j] for m in b_metrics])) for j in JOINTS_ALL},
            "stage_means_s": {k: float(np.mean([m["stage_means_s"][k] for m in b_metrics])) for k in STAGES},
        },
        "v020": {
            "runs": [m["run_id"] for m in v_metrics],
            "red_sorted_total": sum(m["red_sorted"] for m in v_metrics),
            "blue_sorted_total": sum(m["blue_sorted"] for m in v_metrics),
            "distractors_skipped_total": sum(m["distractors_skipped"] for m in v_metrics),
            "gt_red_in_bucket_total": sum((m["gt"] or {}).get("red_in_bucket", 0) for m in v_metrics),
            "gt_blue_in_bucket_total": sum((m["gt"] or {}).get("blue_in_bucket", 0) for m in v_metrics),
            "gt_distractors_on_puck_total": sum((m["gt"] or {}).get("distractors_on_puck", 0) for m in v_metrics),
            "min_puck_dist_m": min(
                (m["gt"]["min_puck_dist_m"] for m in v_metrics if m["gt"] and m["gt"].get("min_puck_dist_m") is not None),
                default=None,
            ),
            "cycle_mean_s": float(np.mean(v_all_cycles)),
            "cycle_std_s": float(np.std(v_all_cycles, ddof=1)) if len(v_all_cycles) > 1 else 0.0,
            "cycle_ci95_s": 1.96 * float(np.std(v_all_cycles, ddof=1)) / math.sqrt(max(1, len(v_all_cycles))),
            "attach_lat_mean_s": agg_mean(v_metrics, "attach_lat_mean_s"),
            "detach_lat_mean_s": agg_mean(v_metrics, "detach_lat_mean_s"),
            "cam_coverage_pct": agg_mean(v_metrics, "cam_pct"),
            "color_precision_pct": agg_mean(v_metrics, "color_precision_pct"),
            "upright_accuracy_pct": agg_mean(v_metrics, "upright_pct"),
            "rms_error": {j: float(np.mean([m["rms_error"][j] for m in v_metrics])) for j in JOINTS_ALL},
            "stage_means_s": {k: float(np.mean([m["stage_means_s"][k] for m in v_metrics])) for k in STAGES},
            "per_run": [
                {
                    "run_id": m["run_id"],
                    "sim_elapsed_s": round(m["sim_elapsed_s"], 2),
                    "wall_elapsed_s": round(m["wall_elapsed_s"], 2),
                    "rtf": round(m["rtf"], 3),
                    "red": m["red_sorted"],
                    "blue": m["blue_sorted"],
                    "dist": m["distractors_skipped"],
                    "gt_red": (m["gt"] or {}).get("red_in_bucket"),
                    "gt_blue": (m["gt"] or {}).get("blue_in_bucket"),
                    "gt_dist": (m["gt"] or {}).get("distractors_on_puck"),
                    "min_puck_dist_m": (m["gt"] or {}).get("min_puck_dist_m"),
                    "cycle_mean_s": round(m["cycle_mean_s"], 2),
                    "cam_pct": round(m["cam_pct"], 1),
                    "attach_lat_s": round(m["attach_lat_mean_s"], 3),
                    "detach_lat_s": round(m["detach_lat_mean_s"], 3),
                }
                for m in v_metrics
            ],
        },
    }
    (audits_dir / "comparison_summary.json").write_text(json.dumps(comparison, indent=2), encoding="utf-8")

    plt.rcParams.update({
        "font.size": 10,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.labelsize": 9.5,
        "axes.grid": True,
        "grid.alpha": 0.28,
        "figure.facecolor": "white",
    })

    # ------------------------------------------------------------------
    # Plot 1: media/baseline_vs_v020_comparison.png (4-panel dashboard)
    # ------------------------------------------------------------------
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.6), dpi=200)
    b_col, v_col = "#7f8c8d", "#1e88e5"

    # (a) Cycle time
    ax = axes[0, 0]
    vals = [comparison["baseline"]["cycle_mean_s"], comparison["v020"]["cycle_mean_s"]]
    errs = [comparison["baseline"]["cycle_std_s"], comparison["v020"]["cycle_std_s"]]
    bars = ax.bar([f"Pre-Fix\n(n={len(b_metrics)} runs)", f"v0.2.0\n(n={len(v_metrics)} runs)"], vals, yerr=errs,
                  color=[b_col, v_col], edgecolor="black", capsize=6, width=0.5)
    for br, val, err in zip(bars, vals, errs):
        ax.text(br.get_x() + br.get_width() / 2, val + err + 0.35, f"{val:.2f} ± {err:.2f} s",
                ha="center", va="bottom", fontweight="bold", fontsize=9.5)
    speedup_pct = 100.0 * (vals[0] - vals[1]) / max(vals[0], 1e-6)
    ax.set_title(f"(a) Target Manipulation Cycle Time ({speedup_pct:.1f}% faster)")
    ax.set_ylabel("Cycle Time per Target (sim s)")
    ax.set_ylim(0, max(vals) + max(errs) + 3.0)

    # (b) Attach / Detach latency
    ax = axes[0, 1]
    x = np.arange(2)
    w = 0.34
    b_lat = [comparison["baseline"]["attach_lat_mean_s"], comparison["baseline"]["detach_lat_mean_s"]]
    v_lat = [comparison["v020"]["attach_lat_mean_s"], comparison["v020"]["detach_lat_mean_s"]]
    br1 = ax.bar(x - w / 2, b_lat, w, color=b_col, edgecolor="black", label="Pre-Fix (gz topic CLI)")
    br2 = ax.bar(x + w / 2, v_lat, w, color="#1baf7a", edgecolor="black", label="v0.2.0 (Bridged Empty + state)")
    for grp in (br1, br2):
        for b in grp:
            h = b.get_height()
            ax.text(b.get_x() + b.get_width() / 2, h + 0.04, f"{h:.2f} s", ha="center", va="bottom", fontsize=8.8, fontweight="bold")
    ax.set_xticks(x)
    ax.set_xticklabels(["Attach Confirm", "Detach Confirm"])
    ax.set_ylabel("Mean Confirmation Latency (sim s)")
    ax.set_title("(b) DetachableJoint Attach / Detach Latency")
    ax.set_ylim(0, max(b_lat + v_lat) + 0.45)
    ax.legend(fontsize=8.5)

    # (c) Camera coverage & upright pose accuracy
    ax = axes[1, 0]
    cats = ["Camera\nCoverage (%)", "Upright Pose\nAccuracy (%)"]
    b_vis = [comparison["baseline"]["cam_coverage_pct"], comparison["baseline"]["upright_accuracy_pct"]]
    v_vis = [comparison["v020"]["cam_coverage_pct"], comparison["v020"]["upright_accuracy_pct"]]
    br1 = ax.bar(x - w / 2, b_vis, w, color=b_col, edgecolor="black", label="Pre-Fix Baseline")
    br2 = ax.bar(x + w / 2, v_vis, w, color="#eb6834", edgecolor="black", label="v0.2.0 (HSV+RGB + PCA)")
    for grp in (br1, br2):
        for b in grp:
            h = b.get_height()
            ax.text(b.get_x() + b.get_width() / 2, h + 2.0, f"{h:.0f}%", ha="center", va="bottom", fontsize=9, fontweight="bold")
    ax.set_xticks(x)
    ax.set_xticklabels(cats)
    ax.set_ylabel("Percentage (%)")
    ax.set_title("(c) Vision Coverage & Upright Pose Classification")
    ax.set_ylim(0, 134)
    ax.legend(loc="upper center", ncol=2, fontsize=8.2)

    # (d) Joint tracking RMS error
    ax = axes[1, 1]
    xj = np.arange(len(JOINTS_ARM))
    b_rms = [comparison["baseline"]["rms_error"][j] for j in JOINTS_ARM]
    v_rms = [comparison["v020"]["rms_error"][j] for j in JOINTS_ARM]
    br1 = ax.bar(xj - w / 2, b_rms, w, color=b_col, edgecolor="black", label="Pre-Fix PD")
    br2 = ax.bar(xj + w / 2, v_rms, w, color=v_col, edgecolor="black", label="v0.2.0 Retuned PD")
    for grp in (br1, br2):
        for b in grp:
            h = b.get_height()
            ax.text(b.get_x() + b.get_width() / 2, h + 0.012, f"{h:.3f}", ha="center", va="bottom", fontsize=7.8, fontweight="bold")
    ax.set_xticks(xj)
    ax.set_xticklabels(["joint_1", "joint_2", "joint_3", "joint_4"])
    ax.set_ylabel("RMS Tracking Error (rad)")
    ax.set_title("(d) Joint Tracking RMS Error (Pre-Fix vs. Retuned PD)")
    ax.set_ylim(0, max(b_rms + v_rms) * 1.24 + 0.05)
    ax.legend(fontsize=8.5)

    plt.suptitle("Pre-Fix Baseline vs. v0.2.0 Live Gazebo Harmonic Benchmark", fontsize=13.5, fontweight="bold", y=0.98)
    plt.tight_layout(rect=[0, 0, 1, 0.955])
    plt.savefig(media_dir / "baseline_vs_v020_comparison.png")
    plt.close()

    # ------------------------------------------------------------------
    # Plot 2: media/v020_5run_benchmark.png (3-panel dashboard)
    # ------------------------------------------------------------------
    fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(16.5, 5.4), dpi=200)

    # (a) Per-run mean cycle time across all v0.2.0 runs
    r_labels = [f"R{i+1}" for i in range(len(v_metrics))]
    r_means = [m["cycle_mean_s"] for m in v_metrics]
    r_stds = [m["cycle_std_s"] for m in v_metrics]
    xr = np.arange(len(v_metrics))
    bars = ax1.bar(xr, r_means, yerr=r_stds, color="#2a78d6", edgecolor="black", capsize=5, width=0.58)
    ax1.axhline(comparison["v020"]["cycle_mean_s"], color="#e34948", ls="--", lw=1.6,
                label=f"v0.2.0 Mean ({comparison['v020']['cycle_mean_s']:.2f} s)")
    ax1.axhline(comparison["baseline"]["cycle_mean_s"], color="#7f8c8d", ls=":", lw=1.6,
                label=f"Baseline Mean ({comparison['baseline']['cycle_mean_s']:.2f} s)")
    for b, mv, sd in zip(bars, r_means, r_stds):
        ax1.text(b.get_x() + b.get_width() / 2, mv + sd + 0.18, f"{mv:.2f}s", ha="center", va="bottom", fontsize=8.5, fontweight="bold")
    ax1.set_xticks(xr)
    ax1.set_xticklabels(r_labels)
    ax1.set_ylabel("Mean Cycle Time per Target (sim s)")
    ax1.set_title("(a) Cycle Time Consistency Across Runs")
    top_bar = max(mv + sd for mv, sd in zip(r_means, r_stds)) if r_means else 10.0
    ax1.set_ylim(0, max(comparison["baseline"]["cycle_mean_s"], top_bar) + 2.4)
    ax1.legend(fontsize=8, loc="lower right")

    # (b) 8-stage breakdown
    y_pos = np.arange(len(STAGES))
    h = 0.38
    b_stg = [comparison["baseline"]["stage_means_s"][k] for k in STAGES]
    v_stg = [comparison["v020"]["stage_means_s"][k] for k in STAGES]
    ax2.barh(y_pos - h / 2, b_stg, height=h, color=b_col, edgecolor="black", label="Pre-Fix Mean")
    ax2.barh(y_pos + h / 2, v_stg, height=h, color="#1baf7a", edgecolor="black", label="v0.2.0 Mean")
    ax2.set_yticks(y_pos)
    ax2.set_yticklabels(STAGES, fontsize=8.8)
    ax2.invert_yaxis()
    ax2.set_xlabel("Mean Stage Duration (sim s)")
    ax2.set_title("(b) 8-Stage Manipulation Breakdown")
    ax2.set_xlim(0, max(b_stg + v_stg, default=2.5) * 1.18)
    ax2.legend(fontsize=8, loc="upper right")

    # (c) 3D Ground-Truth Bucket Landing Scatter (bucket-local XY inside +/-62 mm inner cavity)
    cav = patches.Rectangle((-62, -62), 124, 124, linewidth=1.8, edgecolor="#222222", facecolor="#f7f7f7", zorder=1)
    ax3.add_patch(cav)
    rx, ry, bx, by = [], [], [], []
    for m in v_metrics:
        if not m["gt"]:
            continue
        for pdata in m["gt"].get("parts", {}).values():
            lxy = pdata.get("local_xy")
            if not lxy:
                continue
            if pdata["color"] == "RED":
                rx.append(lxy[0] * 1000.0)
                ry.append(lxy[1] * 1000.0)
            elif pdata["color"] == "BLUE":
                bx.append(lxy[0] * 1000.0)
                by.append(lxy[1] * 1000.0)
    ax3.scatter(rx, ry, c="#e53935", s=42, alpha=0.8, marker="o", zorder=3, label=f"RED Landings (n={len(rx)})")
    ax3.scatter(bx, by, c="#1e88e5", s=42, alpha=0.8, marker="^", zorder=3, label=f"BLUE Landings (n={len(bx)})")
    ax3.axvline(0, color="#9e9e9e", ls=":", lw=1.0)
    ax3.axhline(0, color="#9e9e9e", ls=":", lw=1.0)
    ax3.set_xlim(-74, 74)
    ax3.set_ylim(-74, 74)
    ax3.set_aspect("equal")
    ax3.set_xlabel("Bucket-Local Radial X (mm)")
    ax3.set_ylabel("Bucket-Local Tangential Y (mm)")
    ax3.set_title("(c) Verified 3D Bucket Landing Positions")
    ax3.legend(fontsize=8, loc="lower left")

    plt.tight_layout()
    plt.savefig(media_dir / "v020_5run_benchmark.png")
    plt.close()

    # ------------------------------------------------------------------
    # Plot 3: media/v020_joint_and_conveyor.png (Pre-Fix vs. v0.2.0 error overlay)
    # ------------------------------------------------------------------
    rep_b = baseline_runs[-1]
    rep_v = v020_runs[-1]
    mt_b = rep_b["motion"]
    mt_v = rep_v["motion"]
    t_b = np.array([float(r["sim_time_s"]) for r in mt_b], dtype=float)
    t_b = t_b - t_b[0]
    t_v = np.array([float(r["sim_time_s"]) for r in mt_v], dtype=float)
    t_v = t_v - t_v[0]
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 7.5), dpi=200)
    for j_name, title_str, ax, col in [
        ("joint_1", "Waist Yaw $q_1$ Tracking Error (rad)", axes[0, 0], "#2a78d6"),
        ("joint_2", "Shoulder Pitch $q_2$ Tracking Error (rad)", axes[0, 1], "#e34948"),
        ("joint_3", "Wrist Pitch $q_3$ Tracking Error (rad)", axes[1, 0], "#1baf7a"),
        ("finger_left_joint", "Left Finger $q_{f,L}$ Tracking Error (mm)", axes[1, 1], "#6250d6"),
    ]:
        scale = 1000.0 if "finger" in j_name else 1.0
        unit = "mm" if "finger" in j_name else "rad"
        eb = np.array([float(r[f"error_{j_name}"]) for r in mt_b], dtype=float) * scale
        ev = np.array([float(r[f"error_{j_name}"]) for r in mt_v], dtype=float) * scale
        rb = float(np.sqrt(np.mean(eb**2)))
        rv = float(np.sqrt(np.mean(ev**2)))
        ax.plot(t_b, eb, color="#7f8c8d", lw=0.95, alpha=0.72, label=f"Pre-Fix ({rep_b['name']}, RMS={rb:.3f} {unit})")
        ax.plot(t_v, ev, color=col, lw=1.15, alpha=0.95, label=f"v0.2.0 ({rep_v['name']}, RMS={rv:.3f} {unit})")
        ax.axhline(0.0, color="black", lw=0.7, ls=":")
        lo = float(min(eb.min(), ev.min()))
        hi = float(max(eb.max(), ev.max()))
        span = max(hi - lo, 1e-3)
        ax.set_ylim(lo - 0.10 * span, hi + 0.28 * span)
        ax.set_title(title_str)
        ax.set_xlabel("Elapsed Sim Time (s)")
        ax.set_ylabel(f"Tracking Error ({unit})")
        ax.legend(loc="upper right", fontsize=8.0)
    plt.suptitle("Pre-Fix PD vs. v0.2.0 Retuned PD Tracking Error Overlay", fontsize=13.2, fontweight="bold", y=0.98)
    plt.tight_layout(rect=[0, 0, 1, 0.955])
    plt.savefig(media_dir / "v020_joint_and_conveyor.png")
    plt.close()

    print(json.dumps(comparison, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
