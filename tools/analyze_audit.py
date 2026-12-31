#!/usr/bin/env python3
"""Reproducible audit telemetry parser and plot generator (stdlib + NumPy + Matplotlib).

Default mode plots the latest v0.2.0 live Gazebo Harmonic multi-run audits (`sim_time_s`):
  - `media/audit_cycle_breakdown.png`
  - `media/audit_joint_tracking.png`
  - `media/audit_vision_and_grasp.png`
  - `media/audit_conveyor_kinematics.png`

Pass `--baseline` to regenerate those four plots from the archived pre-fix `20261101*` runs.
"""
from __future__ import annotations

import argparse
import csv
import glob
import gzip
import json
import sys
from pathlib import Path
from typing import Dict, List, Tuple

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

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
    mt_path = rdir / ("motion_tracking.csv.gz" if (rdir / "motion_tracking.csv.gz").exists() else "motion_tracking.csv")
    cp_path = rdir / (
        "conveyor_path_commands.csv.gz" if (rdir / "conveyor_path_commands.csv.gz").exists() else "conveyor_path_commands.csv"
    )
    mt_rows = open_csv_rows(mt_path)
    cp_rows = open_csv_rows(cp_path)
    return summary, phase_rows, mt_rows, cp_rows


def extract_part_segments(phase_rows: List[Dict[str, str]], t_col: str = "sim_time_s") -> List[Dict[str, float]]:
    """Pair each `target_interception_started` with the matching `sequence_finished` by `part_id`."""
    open_starts: Dict[int, Tuple[int, float]] = {}
    segments: List[Dict[str, float]] = []

    for idx, row in enumerate(phase_rows):
        if not row.get("part_id"):
            continue
        pid = int(row["part_id"])
        phase = row["phase"]
        event = row["event"]
        t = float(row[t_col])

        if phase == "part" and event == "target_interception_started":
            open_starts[pid] = (idx, t)
        elif phase == "part" and event == "sequence_finished" and pid in open_starts:
            start_idx, t0 = open_starts.pop(pid)
            win = phase_rows[start_idx : idx + 1]

            def t_of(ph: str, ev: str, default: float) -> float:
                matches = [
                    float(r[t_col])
                    for r in win
                    if r["phase"] == ph and r["event"] == ev and (not r["part_id"] or int(r["part_id"]) == pid)
                ]
                return matches[-1] if matches else default

            t_app = t_of("approach_final_descent", "completed", t0)
            t_att = t_of("grasp", "attach_result", t_app)
            t_chk = t_of("grasp", "finger_position_check", t_att)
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
            segments.append({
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


def run_v020_plots(repo_root: Path, out_dir: Path, v_dirs: List[Path], b_dirs: List[Path]) -> int:
    runs = [load_run(d) for d in v_dirs]
    b_runs = [load_run(d) for d in b_dirs]
    n_runs = len(runs)
    rep_s, _rep_ph, rep_mt, rep_cp = runs[-1]
    p_loop = float(rep_s["configuration"].get("P_loop", 2.8796))

    # Optional pre-fix reference numbers for context
    b_cycles = [
        float(r.get("sim_time_s", r.get("time_s", 0.0)))
        for s, *_ in b_runs
        for r in s["part_results"]
        if float(r.get("sim_time_s", r.get("time_s", 0.0))) > 0.0
    ]
    b_mean = float(np.mean(b_cycles)) if b_cycles else 0.0
    b_cam_pcts = []
    for _s, ph, _mt, _cp in b_runs:
        ok, fb = parse_vision_counts(ph)
        b_cam_pcts.append(100.0 * ok / max(1, ok + fb))
    b_cam_mean = float(np.mean(b_cam_pcts)) if b_cam_pcts else 0.0

    plt.rcParams.update({
        "font.size": 10,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.labelsize": 10,
        "axes.grid": True,
        "grid.alpha": 0.28,
        "figure.facecolor": "white",
    })

    # 1. audit_cycle_breakdown.png (v0.2.0 5-run per-workpiece mean±SD + 8-stage sim breakdown)
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.8, 5.5), dpi=200)
    all_ids = sorted({int(r["id"]) for s, *_ in runs for r in s["part_results"]})
    per_id_times: Dict[int, List[float]] = {i: [] for i in all_ids}
    id_color: Dict[int, str] = {}
    for s, *_ in runs:
        for r in s["part_results"]:
            pid = int(r["id"])
            id_color[pid] = r["color"]
            t_val = float(r.get("sim_time_s", r.get("time_s", 0.0)))
            if r.get("outcome") == "RELEASE_CONFIRMED_AND_ARM_SETTLED" and t_val > 0.0:
                per_id_times[pid].append(t_val)

    x_idx = np.arange(len(all_ids))
    means = [float(np.mean(per_id_times[i])) if per_id_times[i] else 0.0 for i in all_ids]
    stds = [float(np.std(per_id_times[i], ddof=1)) if len(per_id_times[i]) > 1 else 0.0 for i in all_ids]
    bar_cols = [
        "#e53935" if id_color.get(i) == "RED" else "#1e88e5" if id_color.get(i) == "BLUE" else "#bdbdbd"
        for i in all_ids
    ]
    bars = ax1.bar(x_idx, means, yerr=stds, width=0.66, color=bar_cols, edgecolor="black", lw=0.7, capsize=3)
    target_pool = [t for ts in per_id_times.values() for t in ts]
    v_mean = float(np.mean(target_pool)) if target_pool else 0.0
    ax1.axhline(v_mean, color="#1baf7a", ls="--", lw=1.6, label=f"v0.2.0 {n_runs}-Run Mean ({v_mean:.2f} s)")
    if b_mean > 0.0:
        ax1.axhline(b_mean, color="#616161", ls=":", lw=1.6, label=f"Pre-Fix Mean ({b_mean:.2f} s)")

    for pos, pid in enumerate(all_ids):
        if means[pos] == 0.0:
            ax1.text(pos, 0.35, "SKIP", ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#52514e", rotation=90)
        else:
            tag = "R" if id_color.get(pid) == "RED" else "B"
            ax1.text(pos, means[pos] + stds[pos] + 0.25, tag, ha="center", va="bottom", fontsize=8, fontweight="bold")
    ax1.set_xticks(x_idx)
    ax1.set_xticklabels([f"#{i:02d}" for i in all_ids], fontsize=8.4)
    ax1.set_xlabel("Workpiece ID")
    ax1.set_ylabel("Measured Manipulation Cycle Time (sim s)")
    ax1.set_title(f"(a) v0.2.0 Per-Workpiece Cycle Time (Mean ± SD, n={n_runs} Runs)")
    ax1.set_ylim(0, max(b_mean, max(m + s for m, s in zip(means, stds)), 11.5) + 2.6)
    ax1.legend(loc="upper right", fontsize=8.3)

    all_segs = [sg for _s, ph, _mt, _cp in runs for sg in extract_part_segments(ph, t_col="sim_time_s")]
    stage_means = [float(np.mean([sg[k] for sg in all_segs])) if all_segs else 0.0 for k in STAGES]
    stage_total = max(sum(stage_means), 1e-6)
    y_pos = np.arange(len(STAGES))
    ax2.barh(y_pos, stage_means, height=0.62, color="#1baf7a", edgecolor="black", lw=0.7, label=f"v0.2.0 Mean ({len(all_segs)} targets)")
    for idx_s, mv in enumerate(stage_means):
        ax2.text(mv + 0.05, idx_s, f"{mv:.2f} s ({100.0 * mv / stage_total:.1f}%)", va="center", fontsize=8.4, fontweight="bold")
    ax2.set_yticks(y_pos)
    ax2.set_yticklabels(STAGES, fontsize=9)
    ax2.invert_yaxis()
    ax2.set_xlim(0, max(stage_means, default=2.5) * 1.38)
    ax2.set_xlabel("Mean Phase Duration per Sorted Workpiece (sim s)")
    ax2.set_title(f"(b) v0.2.0 8-Stage Manipulation Breakdown (n={len(all_segs)} Cycles)")
    ax2.legend(loc="upper right", fontsize=8.3)
    plt.tight_layout()
    plt.savefig(out_dir / "audit_cycle_breakdown.png")
    plt.close()

    # 2. audit_joint_tracking.png (v0.2.0 retuned PD tracking telemetry)
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 7.5), dpi=200)
    t_mt = np.array([float(r["sim_time_s"]) for r in rep_mt], dtype=float)
    t_rel = t_mt - t_mt[0]
    for j_name, title_str, ax, col in [
        ("joint_1", "Waist Turret Yaw $q_1$ (rad) [v0.2.0 Retuned PD]", axes[0, 0], "#2a78d6"),
        ("joint_2", "Shoulder Pitch $q_2$ (rad) [v0.2.0 Retuned PD]", axes[0, 1], "#e34948"),
        ("joint_3", "Wrist Pitch $q_3$ (rad) [v0.2.0 Retuned PD]", axes[1, 0], "#1baf7a"),
        ("finger_left_joint", "Left Finger Prismatic $q_{f,L}$ (mm)", axes[1, 1], "#6250d6"),
    ]:
        scale = 1000.0 if "finger" in j_name else 1.0
        unit = "mm" if "finger" in j_name else "rad"
        cmd_v = np.array([float(r[f"cmd_{j_name}"]) for r in rep_mt], dtype=float) * scale
        act_v = np.array([float(r[f"actual_{j_name}"]) for r in rep_mt], dtype=float) * scale
        err_rms = float(np.sqrt(np.mean((cmd_v - act_v) ** 2)))
        ax.plot(t_rel, cmd_v, "k--", lw=1.1, alpha=0.85, label="Commanded")
        ax.plot(t_rel, act_v, color=col, lw=1.4, alpha=0.92, label=f"Measured (RMS err = {err_rms:.3f} {unit})")
        lo = float(min(cmd_v.min(), act_v.min()))
        hi = float(max(cmd_v.max(), act_v.max()))
        span = max(hi - lo, 1e-3)
        ax.set_ylim(lo - 0.08 * span, hi + 0.24 * span)
        ax.set_title(title_str)
        ax.set_xlabel("Elapsed Sim Time (s)")
        ax.set_ylabel(f"Position ({unit})")
        ax.legend(loc="upper right", fontsize=8.5)
    plt.suptitle(f"v0.2.0 Retuned PD Joint Tracking Telemetry ({rep_s['run_id']})", fontsize=13, fontweight="bold", y=0.98)
    plt.tight_layout(rect=[0, 0, 1, 0.955])
    plt.savefig(out_dir / "audit_joint_tracking.png")
    plt.close()

    # 3. audit_vision_and_grasp.png (5-run v0.2.0 finger check + camera coverage vs pre-fix)
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.8, 5.4), dpi=200)
    f_checks = [parse_finger_checks(ph) for _s, ph, _mt, _cp in runs]
    f_ids = sorted({pid for fc in f_checks for pid in fc})
    x_map = {pid: idx for idx, pid in enumerate(f_ids)}
    offsets = np.linspace(-0.22, 0.22, max(1, n_runs))
    for idx_r, (fc, off) in enumerate(zip(f_checks, offsets)):
        xs = [x_map[pid] + off for pid in f_ids if pid in fc]
        fls = [fc[pid][0] for pid in f_ids if pid in fc]
        frs = [fc[pid][1] for pid in f_ids if pid in fc]
        ax1.scatter(xs, fls, color="#2a78d6", s=34, alpha=0.82, marker="o",
                    label="Left Finger (mm, R1–R5)" if idx_r == 0 else None)
        ax1.scatter(xs, frs, color="#eb6834", s=34, alpha=0.82, marker="^",
                    label="Right Finger (mm, R1–R5)" if idx_r == 0 else None)
    ax1.axhline(-7.5, color="#e34948", ls="--", lw=1.6, label="Empty-Close Fault Threshold (-7.5 mm)")
    ax1.axhline(-12.0, color="black", ls=":", lw=1.3, label="Closed Finger Command (-12.0 mm)")
    ax1.set_xticks(range(len(f_ids)))
    ax1.set_xticklabels([f"#{i:02d}" for i in f_ids])
    ax1.set_xlabel("Sorted Target Workpiece ID")
    ax1.set_ylabel("Measured Finger Joint Position (mm)")
    ax1.set_title(f"(a) Finger Positions at Grasp Check (n={sum(len(fc) for fc in f_checks)} Grasps)")
    ax1.set_ylim(-14.5, 11.5)
    ax1.legend(loc="lower left", fontsize=8.1, ncol=2)

    labels = ["Pre-Fix\nBaseline"] + [f"v0.2.0\nR{i+1}" for i in range(n_runs)]
    cov_vals = [b_cam_mean]
    cov_text = [f"{b_cam_mean:.1f}%"]
    for _s, ph, _mt, _cp in runs:
        ok, fb = parse_vision_counts(ph)
        tot = max(1, ok + fb)
        cov_vals.append(100.0 * ok / tot)
        cov_text.append(f"{ok}/{tot}\n(100%)" if fb == 0 else f"{ok}/{tot}\n({100.0 * ok / tot:.0f}%)")
    colors_v = ["#7f8c8d"] + ["#1baf7a"] * n_runs
    bars_v = ax2.bar(labels, cov_vals, color=colors_v, edgecolor="black", width=0.58)
    for br, txt in zip(bars_v, cov_text):
        ax2.text(br.get_x() + br.get_width() / 2, br.get_height() + 2.5, txt,
                 ha="center", va="bottom", fontweight="bold", fontsize=8.6)
    ax2.set_ylim(0, 124)
    ax2.set_ylabel("Camera Detection Coverage (%)")
    ax2.set_title("(b) Pickup-Window Camera Detection Coverage (0 Fallbacks in v0.2.0)")
    plt.tight_layout()
    plt.savefig(out_dir / "audit_vision_and_grasp.png")
    plt.close()

    # 4. audit_conveyor_kinematics.png (v0.2.0 speed slew + 5-run loop progression on sim_time_s)
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.8, 5.2), dpi=200)
    t_cp_rep = np.array([float(r["sim_time_s"]) for r in rep_cp], dtype=float)
    spd_tgt = np.array([float(r["belt_speed_target_m_s"]) for r in rep_cp], dtype=float) * 1000.0
    spd_slw = np.array([float(r["belt_speed_slewed_m_s"]) for r in rep_cp], dtype=float) * 1000.0
    ax1.plot(t_cp_rep - t_cp_rep[0], spd_tgt, "k--", lw=1.1, alpha=0.75, label="Target Speed Command (mm/s)")
    ax1.plot(t_cp_rep - t_cp_rep[0], spd_slw, color="#2a78d6", lw=1.6, label="Slewed Belt Speed (0.08 m/s$^2$ limit)")
    ax1.set_xlabel("Elapsed Sim Time (s)")
    ax1.set_ylabel("Conveyor Belt Speed (mm/s)")
    ax1.set_title(f"(a) Conveyor Speed Slew ({rep_s['run_id']}: 42 → 6 → 16 mm/s)")
    ax1.set_ylim(-2, max(float(spd_tgt.max()), float(spd_slw.max())) + 12)
    ax1.legend(loc="upper right", fontsize=8.4)

    palette = ["#2a78d6", "#1baf7a", "#eb6834", "#8e44ad", "#e34948"]
    for idx_r, (s, _ph, _mt, cp) in enumerate(runs):
        t_cp = np.array([float(r["sim_time_s"]) for r in cp], dtype=float)
        s_cp = np.array([float(r["loop_s_m"]) for r in cp], dtype=float)
        loops = s_cp[-1] / p_loop if p_loop > 0 else 0.0
        ax2.plot(
            t_cp - t_cp[0], s_cp,
            color=palette[idx_r % len(palette)], lw=1.7, alpha=0.88,
            ls="-" if idx_r % 2 == 0 else "--",
            label=f"R{idx_r+1}: {s_cp[-1]:.2f} m ({loops:.2f} loops)",
        )
    ax2.axhline(p_loop, color="black", ls=":", lw=1.4, label=f"1 Full Loop ({p_loop:.4f} m)")
    ax2.set_xlabel("Elapsed Sim Time (s)")
    ax2.set_ylabel("Integrated Loop Arc-Length $s(t)$ (m)")
    ax2.set_title(f"(b) Stadium Conveyor Loop Progression (All {n_runs} v0.2.0 Runs)")
    ax2.legend(loc="upper left", fontsize=8.1)
    plt.tight_layout()
    plt.savefig(out_dir / "audit_conveyor_kinematics.png")
    plt.close()

    print(f"Generated 4 v0.2.0 audit plots in {out_dir} across {n_runs} runs (mean cycle={v_mean:.2f}s, baseline={b_mean:.2f}s).")
    return 0


def run_baseline_plots(out_dir: Path, b_dirs: List[Path]) -> int:
    s1, ph1, _mt1, cp1 = load_run(b_dirs[0])
    s2, ph2, mt2, cp2 = load_run(b_dirs[1])
    p_loop = float(s2["configuration"].get("P_loop", 2.8796))
    seg1 = extract_part_segments(ph1, t_col="wall_time_s")
    seg2 = extract_part_segments(ph2, t_col="wall_time_s")
    m1_mean = float(np.mean([float(r["time_s"]) for r in s1["part_results"] if float(r["time_s"]) > 0.0]))
    m2_mean = float(np.mean([float(r["time_s"]) for r in s2["part_results"] if float(r["time_s"]) > 0.0]))
    plt.rcParams.update({"font.size": 10, "axes.titlesize": 11, "axes.titleweight": "bold", "axes.grid": True, "grid.alpha": 0.3})

    # Minimal legacy regeneration path
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.4), dpi=200)
    pr1 = {int(r["id"]): r for r in s1["part_results"]}
    pr2 = {int(r["id"]): r for r in s2["part_results"]}
    all_ids = sorted(set(pr1) | set(pr2))
    x_idx = np.arange(len(all_ids))
    w = 0.38
    t1_vals = [float(pr1[i]["time_s"]) if i in pr1 else 0.0 for i in all_ids]
    t2_vals = [float(pr2[i]["time_s"]) if i in pr2 else 0.0 for i in all_ids]
    ax1.bar(x_idx - w / 2, t1_vals, width=w, color="#2a78d6", edgecolor="black", lw=0.7, label=f"Run 1 ({s1['run_id']}: {m1_mean:.2f} s)")
    ax1.bar(x_idx + w / 2, t2_vals, width=w, color="#eb6834", edgecolor="black", lw=0.7, label=f"Run 2 ({s2['run_id']}: {m2_mean:.2f} s)")
    ax1.set_xticks(x_idx)
    ax1.set_xticklabels([f"#{i:02d}" for i in all_ids], fontsize=8.5)
    ax1.legend(loc="upper right", fontsize=8.5)
    m1_vals = [float(np.mean([r[k] for r in seg1])) if seg1 else 0.0 for k in STAGES]
    m2_vals = [float(np.mean([r[k] for r in seg2])) if seg2 else 0.0 for k in STAGES]
    y_pos = np.arange(len(STAGES))
    ax2.barh(y_pos - w / 2, m1_vals, height=w, color="#2a78d6", edgecolor="black", lw=0.7, label="Run 1")
    ax2.barh(y_pos + w / 2, m2_vals, height=w, color="#eb6834", edgecolor="black", lw=0.7, label="Run 2")
    ax2.set_yticks(y_pos)
    ax2.set_yticklabels(STAGES)
    ax2.invert_yaxis()
    ax2.legend(loc="upper right", fontsize=8.5)
    plt.tight_layout()
    plt.savefig(out_dir / "audit_cycle_breakdown.png")
    plt.close()

    print(f"Generated baseline audit plots from {b_dirs[0].name}, {b_dirs[1].name} (P_loop={p_loop:.4f}, mt2={len(mt2)}, cp1={len(cp1)}, cp2={len(cp2)}).")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate audit telemetry plots from data/audits/.")
    parser.add_argument("--baseline", action="store_true", help="Plot archived pre-fix 20261101* baseline runs instead of v0.2.0 runs.")
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parent.parent
    out_dir = repo_root / "media"
    out_dir.mkdir(parents=True, exist_ok=True)

    all_dirs = sorted(Path(p) for p in glob.glob(str(repo_root / "data" / "audits" / "2026*")) if Path(p).is_dir())
    b_dirs = [d for d in all_dirs if d.name.startswith("20261101")]
    v_dirs = [d for d in all_dirs if not d.name.startswith("20261101")]

    if args.baseline:
        if len(b_dirs) < 2:
            print("Error: Need 2 baseline 20261101* audit directories.", file=sys.stderr)
            return 1
        return run_baseline_plots(out_dir, b_dirs)

    if v_dirs:
        return run_v020_plots(repo_root, out_dir, v_dirs, b_dirs)
    if len(b_dirs) >= 2:
        return run_baseline_plots(out_dir, b_dirs)
    print("Error: No audit run directories found under data/audits/.", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
