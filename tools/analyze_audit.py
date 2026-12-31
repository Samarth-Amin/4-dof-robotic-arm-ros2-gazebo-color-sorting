#!/usr/bin/env python3
"""Reproducible audit telemetry parser and plot generator (stdlib + NumPy + Matplotlib).

Removes hardcoded metrics, removes the pandas dependency, matches phase segments
by `part_id`, and aligns Run 1 / Run 2 finger checks by `part_id`.
"""
from __future__ import annotations

import csv
import glob
import gzip
import json
import os
import sys
from pathlib import Path
from typing import Dict, List, Tuple

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def open_csv_rows(path: Path) -> List[Dict[str, str]]:
    if path.suffix == ".gz":
        with gzip.open(path, "rt", encoding="utf-8", newline="") as fh:
            return list(csv.DictReader(fh))
    with path.open("r", encoding="utf-8", newline="") as fh:
        return list(csv.DictReader(fh))


def load_run(rdir: Path):
    with (rdir / "run_summary.json").open("r", encoding="utf-8") as fh:
        summary = json.load(fh)
    phase_rows = open_csv_rows(rdir / "phase_events.csv")
    mt_path = rdir / "motion_tracking.csv.gz"
    if not mt_path.exists():
        mt_path = rdir / "motion_tracking.csv"
    cp_path = rdir / "conveyor_path_commands.csv.gz"
    if not cp_path.exists():
        cp_path = rdir / "conveyor_path_commands.csv"
    mt_rows = open_csv_rows(mt_path)
    cp_rows = open_csv_rows(cp_path)
    return summary, phase_rows, mt_rows, cp_rows


def mean_target_time(summary: dict) -> float:
    times = [float(r["time_s"]) for r in summary["part_results"] if float(r["time_s"]) > 0.0]
    return float(np.mean(times)) if times else 0.0


def extract_part_segments(phase_rows: List[Dict[str, str]]) -> List[Dict[str, float]]:
    """Pair each `target_interception_started` with the next `sequence_finished` of the same part_id."""
    open_starts: Dict[int, Tuple[int, float]] = {}
    segments: List[Dict[str, float]] = []

    for idx, row in enumerate(phase_rows):
        if not row.get("part_id"):
            continue
        pid = int(row["part_id"])
        phase = row["phase"]
        event = row["event"]
        t = float(row["wall_time_s"])

        if phase == "part" and event == "target_interception_started":
            open_starts[pid] = (idx, t)
        elif phase == "part" and event == "sequence_finished" and pid in open_starts:
            start_idx, t0 = open_starts.pop(pid)
            win = phase_rows[start_idx : idx + 1]

            def t_of(ph: str, ev: str, default: float) -> float:
                matches = [
                    float(r["wall_time_s"])
                    for r in win
                    if r["phase"] == ph and r["event"] == ev and (not r["part_id"] or int(r["part_id"]) == pid)
                ]
                return matches[-1] if matches else default

            t_app = t_of("approach_final_descent", "completed", t0)
            t_att = t_of("grasp", "attach_result", t_app)
            t_chk = t_of("grasp", "finger_position_check", t_att)
            t_lft = t_of("lift_clear_of_cradle", "completed", t_chk)
            t_trn = t_of("transport_to_bucket_hover", "completed", t_lft)
            t_drp = t_of("bucket", "drop_pose_arrival_check", t_trn)
            t_rel = t_of("release", "detach_result", t_drp)
            segments.append({
                "part_id": float(pid),
                "Approach": t_app - t0,
                "Attach Wait": t_att - t_app,
                "Close & Check": t_chk - t_att,
                "Lift": t_lft - t_chk,
                "Transport": t_trn - t_lft,
                "Bucket Settle": t_drp - t_trn,
                "Release & Open": t_rel - t_drp,
                "Retract & Return": t - t_rel,
                "Total": t - t0,
            })
    return segments


def parse_finger_checks(phase_rows: List[Dict[str, str]]) -> Dict[int, Tuple[float, float]]:
    out: Dict[int, Tuple[float, float]] = {}
    for row in phase_rows:
        if row["phase"] == "grasp" and row["event"] == "finger_position_check" and row.get("part_id"):
            d = json.loads(row["details"])
            out[int(row["part_id"])] = (
                float(d.get("finger_left_m", 0.0)) * 1000.0,
                float(d.get("finger_right_m", 0.0)) * 1000.0,
            )
    return out


def parse_vision_counts(phase_rows: List[Dict[str, str]]) -> Tuple[int, int]:
    cam_ok = 0
    fallback = 0
    for row in phase_rows:
        if row["phase"] == "vision" and row["event"] == "classification":
            d = json.loads(row["details"])
            if d.get("camera_detection_available"):
                cam_ok += 1
            else:
                fallback += 1
    return cam_ok, fallback


def main() -> int:
    repo_root = Path(__file__).resolve().parent.parent
    out_dir = repo_root / "media"
    out_dir.mkdir(parents=True, exist_ok=True)

    run_dirs = sorted(Path(p) for p in glob.glob(str(repo_root / "data" / "audits" / "2026*")) if Path(p).is_dir())
    if len(run_dirs) < 2:
        alt = sorted(Path(p) for p in glob.glob(os.path.expanduser("~/.ros/robot_sorting_audits/2026*")) if Path(p).is_dir())
        run_dirs = alt[-2:]
    if len(run_dirs) < 2:
        print("Error: Need at least two audit run directories under data/audits/.", file=sys.stderr)
        return 1

    s1, ph1, _mt1, cp1 = load_run(run_dirs[0])
    s2, ph2, mt2, cp2 = load_run(run_dirs[1])
    cfg = s2["configuration"]
    p_loop = float(cfg.get("P_loop", 2.8796))

    seg1 = extract_part_segments(ph1)
    seg2 = extract_part_segments(ph2)
    m1_mean = mean_target_time(s1)
    m2_mean = mean_target_time(s2)

    plt.rcParams.update({
        "font.size": 10,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.labelsize": 10,
        "axes.grid": True,
        "grid.alpha": 0.3,
        "figure.facecolor": "white",
    })

    # 1. audit_cycle_breakdown.png
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.4), dpi=200)
    pr1 = {int(r["id"]): r for r in s1["part_results"]}
    pr2 = {int(r["id"]): r for r in s2["part_results"]}
    all_ids = sorted(set(pr1) | set(pr2))
    x_idx = np.arange(len(all_ids))
    w = 0.38
    t1_vals = [float(pr1[i]["time_s"]) if i in pr1 else 0.0 for i in all_ids]
    t2_vals = [float(pr2[i]["time_s"]) if i in pr2 else 0.0 for i in all_ids]

    ax1.bar(x_idx - w / 2, t1_vals, width=w, color="#2a78d6", edgecolor="black", lw=0.7,
            label=f"Run 1 ({s1['run_id']}: mean {m1_mean:.2f} s)")
    ax1.bar(x_idx + w / 2, t2_vals, width=w, color="#eb6834", edgecolor="black", lw=0.7,
            label=f"Run 2 ({s2['run_id']}: mean {m2_mean:.2f} s)")

    for pos, pid in enumerate(all_ids):
        v1, v2 = t1_vals[pos], t2_vals[pos]
        if v1 == 0.0 and v2 == 0.0:
            ax1.text(pos, 0.35, "SKIP", ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#52514e", rotation=90)
        else:
            color = (pr1.get(pid) or pr2[pid])["color"]
            tag = "R" if color == "RED" else "B" if color == "BLUE" else "?"
            ax1.text(pos, max(v1, v2) + 0.25, tag, ha="center", va="bottom", fontsize=8, fontweight="bold")
    ax1.set_xticks(x_idx)
    ax1.set_xticklabels([f"#{i:02d}" for i in all_ids], fontsize=8.5)
    ax1.set_xlabel("Workpiece ID")
    ax1.set_ylabel("Measured Manipulation Cycle Time (s)")
    ax1.set_title("(a) Per-Workpiece Cycle Time Across Both Runs")
    ax1.set_ylim(0, max(max(t1_vals + t2_vals, default=12.0) + 2.0, 14.8))
    ax1.legend(loc="upper right", fontsize=8.5)

    stages = ["Approach", "Attach Wait", "Close & Check", "Lift", "Transport", "Bucket Settle", "Release & Open", "Retract & Return"]
    m1_vals = [float(np.mean([r[k] for r in seg1])) if seg1 else 0.0 for k in stages]
    m2_vals = [float(np.mean([r[k] for r in seg2])) if seg2 else 0.0 for k in stages]
    y_pos = np.arange(len(stages))
    ax2.barh(y_pos - w / 2, m1_vals, height=w, color="#2a78d6", edgecolor="black", lw=0.7, label="Run 1 Mean (s)")
    ax2.barh(y_pos + w / 2, m2_vals, height=w, color="#eb6834", edgecolor="black", lw=0.7, label="Run 2 Mean (s)")
    for idx_s, (v1, v2) in enumerate(zip(m1_vals, m2_vals)):
        ax2.text(max(v1, v2) + 0.05, idx_s, f"{v1:.2f}s / {v2:.2f}s", va="center", fontsize=8.5, fontweight="bold")
    ax2.set_yticks(y_pos)
    ax2.set_yticklabels(stages)
    ax2.invert_yaxis()
    ax2.set_xlim(0, max(max(m1_vals + m2_vals, default=2.5) + 0.8, 3.1))
    ax2.set_xlabel("Mean Phase Duration per Sorted Workpiece (s)")
    ax2.set_title("(b) Measured 8-Stage Manipulation Breakdown")
    ax2.legend(loc="lower right", fontsize=8.5)
    plt.tight_layout()
    plt.savefig(out_dir / "audit_cycle_breakdown.png")
    plt.close()

    # 2. audit_joint_tracking.png
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 7.5), dpi=200)
    t_mt = np.array([float(r["wall_time_s"]) for r in mt2], dtype=float)
    t_rel = t_mt - t_mt[0]
    for j_name, title_str, ax, col in [
        ("joint_1", "Waist Turret Yaw $q_1$ (rad)", axes[0, 0], "#2a78d6"),
        ("joint_2", "Shoulder Pitch $q_2$ (rad)", axes[0, 1], "#e34948"),
        ("joint_3", "Wrist Pitch $q_3$ (rad)", axes[1, 0], "#1baf7a"),
        ("finger_left_joint", "Left Finger Prismatic $q_{f,L}$ (mm)", axes[1, 1], "#6250d6"),
    ]:
        scale = 1000.0 if "finger" in j_name else 1.0
        unit = "mm" if "finger" in j_name else "rad"
        cmd_v = np.array([float(r[f"cmd_{j_name}"]) for r in mt2], dtype=float) * scale
        act_v = np.array([float(r[f"actual_{j_name}"]) for r in mt2], dtype=float) * scale
        err_rms = float(np.sqrt(np.mean((cmd_v - act_v) ** 2)))
        ax.plot(t_rel, cmd_v, "k--", lw=1.2, alpha=0.85, label="Commanded")
        ax.plot(t_rel, act_v, color=col, lw=1.4, alpha=0.9, label=f"Measured (RMS err = {err_rms:.3f} {unit})")
        ax.set_title(title_str)
        ax.set_xlabel("Elapsed Run Time (s)")
        ax.set_ylabel(f"Position ({unit})")
        ax.legend(loc="upper right", fontsize=8.5)
    plt.tight_layout()
    plt.savefig(out_dir / "audit_joint_tracking.png")
    plt.close()

    # 3. audit_vision_and_grasp.png (aligned by part_id & dynamically counted)
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.2), dpi=200)
    fc1 = parse_finger_checks(ph1)
    fc2 = parse_finger_checks(ph2)
    f_ids = sorted(set(fc1) | set(fc2))
    x_map = {pid: idx for idx, pid in enumerate(f_ids)}

    for label_prefix, fc, offset, color in (
        ("Run 1", fc1, -0.12, "#2a78d6"),
        ("Run 2", fc2, +0.12, "#eb6834"),
    ):
        xs = [x_map[pid] + offset for pid in f_ids if pid in fc]
        fls = [fc[pid][0] for pid in f_ids if pid in fc]
        frs = [fc[pid][1] for pid in f_ids if pid in fc]
        ax1.scatter(xs, fls, color=color, s=55, label=f"{label_prefix} Left Finger (mm)")
        ax1.scatter(xs, frs, color=color, marker="^", s=55, label=f"{label_prefix} Right Finger (mm)")

    ax1.axhline(-7.5, color="#e34948", ls="--", lw=1.6, label="Empty-Close Fault Threshold (-7.5 mm)")
    ax1.axhline(-12.0, color="black", ls=":", lw=1.3, label="Closed Finger Command (-12.0 mm)")
    ax1.set_xticks(range(len(f_ids)))
    ax1.set_xticklabels([f"#{i:02d}" for i in f_ids])
    ax1.set_xlabel("Sorted Target Workpiece ID")
    ax1.set_ylabel("Measured Finger Joint Position (mm)")
    ax1.set_title("(a) Finger Positions at Grasp Check")
    ax1.set_ylim(-14.5, 14.0)
    ax1.legend(loc="lower left", fontsize=8)

    r1_cam, r1_fb = parse_vision_counts(ph1)
    r2_cam, r2_fb = parse_vision_counts(ph2)
    r1_tot = max(1, r1_cam + r1_fb)
    r2_tot = max(1, r2_cam + r2_fb)
    cats = ["Run 1\nCamera Det.", "Run 1\nFallback", "Run 2\nCamera Det.", "Run 2\nFallback"]
    counts = [r1_cam, r1_fb, r2_cam, r2_fb]
    totals = [r1_tot, r1_tot, r2_tot, r2_tot]
    bars_v = ax2.bar(cats, counts, color=["#1baf7a", "#eda100", "#1baf7a", "#eda100"], edgecolor="black", width=0.5)
    for br, cv, tv in zip(bars_v, counts, totals):
        ax2.text(br.get_x() + br.get_width() / 2, cv + 0.25, f"{cv}/{tv} ({100 * cv / tv:.0f}%)",
                 ha="center", va="bottom", fontweight="bold", fontsize=9)
    ax2.set_ylim(0, max(counts + [10]) + 2.5)
    ax2.set_ylabel("Workpiece Classification Count")
    ax2.set_title("(b) Pickup-Window Camera Detection vs. Metadata Fallback")
    plt.tight_layout()
    plt.savefig(out_dir / "audit_vision_and_grasp.png")
    plt.close()

    # 4. audit_conveyor_kinematics.png (computed loops from P_loop)
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.0), dpi=200)
    t_cp1 = np.array([float(r["wall_time_s"]) for r in cp1], dtype=float)
    s_cp1 = np.array([float(r["loop_s_m"]) for r in cp1], dtype=float)
    t_cp2 = np.array([float(r["wall_time_s"]) for r in cp2], dtype=float)
    s_cp2 = np.array([float(r["loop_s_m"]) for r in cp2], dtype=float)
    spd_tgt = np.array([float(r["belt_speed_target_m_s"]) for r in cp2], dtype=float) * 1000.0
    spd_slw = np.array([float(r["belt_speed_slewed_m_s"]) for r in cp2], dtype=float) * 1000.0

    ax1.plot(t_cp2 - t_cp2[0], spd_tgt, "k--", lw=1.1, alpha=0.75, label="Target Speed Command (mm/s)")
    ax1.plot(t_cp2 - t_cp2[0], spd_slw, color="#2a78d6", lw=1.6, label="Slewed Belt Speed (0.08 m/s$^2$ limit)")
    ax1.set_xlabel("Elapsed Run Time (s)")
    ax1.set_ylabel("Conveyor Belt Speed (mm/s)")
    ax1.set_title("(a) Conveyor Speed Slew Synchronization (42 -> 6 -> 16 mm/s)")
    ax1.legend(loc="upper right", fontsize=8.5)

    loops1 = s_cp1[-1] / p_loop if p_loop > 0 else 0.0
    loops2 = s_cp2[-1] / p_loop if p_loop > 0 else 0.0
    ax2.plot(t_cp1 - t_cp1[0], s_cp1, color="#2a78d6", lw=2.0,
             label=f"Run 1 Total Travel: {s_cp1[-1]:.2f} m ({loops1:.2f} loops)")
    ax2.plot(t_cp2 - t_cp2[0], s_cp2, color="#eb6834", lw=2.0, ls="--",
             label=f"Run 2 Total Travel: {s_cp2[-1]:.2f} m ({loops2:.2f} loops)")
    ax2.axhline(p_loop, color="black", ls=":", lw=1.4, label=f"1 Full Loop Perimeter ({p_loop:.4f} m)")
    ax2.set_xlabel("Elapsed Run Time (s)")
    ax2.set_ylabel("Integrated Loop Arc-Length $s(t)$ (m)")
    ax2.set_title("(b) Cumulative Stadium Conveyor Loop Progression")
    ax2.legend(loc="upper left", fontsize=8.5)
    plt.tight_layout()
    plt.savefig(out_dir / "audit_conveyor_kinematics.png")
    plt.close()

    print(
        f"Generated all 4 audit plots in {out_dir} "
        f"(Run 1 mean={m1_mean:.2f}s cam={r1_cam}/{r1_tot}, Run 2 mean={m2_mean:.2f}s cam={r2_cam}/{r2_tot})."
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
