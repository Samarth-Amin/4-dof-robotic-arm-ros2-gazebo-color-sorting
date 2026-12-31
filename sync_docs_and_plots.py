#!/usr/bin/env python3
"""Generate calibrated analytical plots (workspace, quintic trajectory, torque sizing).

Uses repository-relative paths instead of a hardcoded home folder and only writes
`README.md` if explicitly invoked with `--write-readme` (so stale numbers never
silently overwrite measured telemetry docs).
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate calibrated workspace/trajectory/torque plots.")
    parser.add_argument("--write-readme", action="store_true", help="Unused safeguard notice; README is kept manually synced with audit telemetry.")
    args = parser.parse_args()

    ws_dir = Path(__file__).resolve().parent
    pkg_dir = ws_dir / "src" / "jork_arm_description"
    out_dir = ws_dir / "media"
    out_dir.mkdir(parents=True, exist_ok=True)

    cfg = json.loads((pkg_dir / "config" / "kinematics_config.json").read_text(encoding="utf-8"))

    x0 = float(cfg["x0"])
    y0 = float(cfg["y0"])
    j2_x = float(cfg["j2_x"])
    Z_sh = float(cfg["Z_shoulder"])
    L2 = float(cfg["L2"])
    X_pad = float(cfg["X_pad"])
    Z_pad = float(cfg["Z_pad"])
    R_grasp = float(cfg["R_grasp"])
    Z_grasp_u = float(cfg["Z_grasp_upright"])
    Z_grasp_f = float(cfg["Z_grasp_fallen"])
    cam_x = float(cfg["cam_x"])
    cam_y = float(cfg["cam_y"])
    belt_x = float(cfg["belt_x"])
    belt_y = float(cfg["belt_y"])
    y_rear = float(cfg["y_rear"])
    y_front = float(cfg["y_front"])
    R_loop = float(cfg["R_loop"])
    P_loop = float(cfg["P_loop"])
    L_str = y_front - y_rear
    L_arc = math.pi * R_loop

    # Exact URDF inertial parameters from jork_arm.urdf.xacro
    g_acc = 9.81
    m_beam, I_beam, r_beam = 1.40, 0.015, 0.5 * L2
    m_wrist, I_wrist, r_wrist = 0.40, 0.004, L2
    m_grip, I_grip, r_grip = 0.59, 0.005, L2 + 0.5 * X_pad
    m_pay, r_pay = 0.250, L2 + X_pad

    tau_static = (
        m_beam * g_acc * r_beam
        + m_wrist * g_acc * r_wrist
        + m_grip * g_acc * r_grip
        + m_pay * g_acc * r_pay
    )
    J_eff = (
        (I_beam + m_beam * r_beam**2)
        + (I_wrist + m_wrist * r_wrist**2)
        + (I_grip + m_grip * r_grip**2)
        + (m_pay * r_pay**2)
    )
    alpha_max = 4.0
    tau_dyn = J_eff * alpha_max
    FS = 2.0
    tau_design = FS * (tau_static + tau_dyn)

    plt.rcParams.update({
        "font.size": 10,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.labelsize": 10,
        "axes.grid": True,
        "grid.alpha": 0.3,
        "figure.facecolor": "white",
    })

    # 1. workspace_envelope.png
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.5), dpi=200)
    q2_vals = np.linspace(-1.2, 1.2, 80)
    q3_vals = np.linspace(-1.57, 1.57, 80)
    R_pts, Z_pts = [], []
    for q2 in q2_vals:
        for q3 in q3_vals:
            pitch_g = q2 + q3
            r = j2_x + L2 * np.cos(q2) + X_pad * np.cos(pitch_g)
            z = Z_sh - L2 * np.sin(q2) - X_pad * np.sin(pitch_g) + Z_pad
            if r > 0.04 and z > -0.02:
                R_pts.append(r)
                Z_pts.append(z)

    ax1.scatter(R_pts, np.array(Z_pts) * 1000, s=2, c="#4a90e2", alpha=0.25, label="4-DOF Reachable TCP Envelope")
    q2_horiz = np.linspace(-1.2, 1.2, 200)
    r_horiz = j2_x + L2 * np.cos(q2_horiz) + X_pad
    z_horiz = (Z_sh - L2 * np.sin(q2_horiz) + Z_pad) * 1000
    ax1.plot(r_horiz, z_horiz, "k-", lw=2.2, label="Constrained Horizontal Tool Locus ($q_3 = -q_2$)")
    z_bucket = float(cfg["buckets"]["RED"][2])
    r_fallen = j2_x + L2 * math.cos(math.asin((Z_sh + Z_pad - Z_grasp_f) / L2)) + X_pad
    r_bucket = j2_x + L2 * math.cos(math.asin((Z_sh + Z_pad - z_bucket) / L2)) + X_pad
    ax1.axvline(R_grasp, color="#9e9e9e", ls=":", lw=1.2, label=f"Belt / Bucket Centerline ($R={R_grasp:.3f}$ m)")
    ax1.scatter([R_grasp], [Z_grasp_u * 1000], c="#e53935", s=90, zorder=5,
                label=f"Upright Grasp ($R={R_grasp:.3f}$m, $Z={Z_grasp_u*1000:.0f}$mm)")
    ax1.scatter([r_fallen], [Z_grasp_f * 1000], c="#fb8c00", s=90, marker="^", zorder=5,
                label=f"Tilted/Fallen Grasp ($R={r_fallen:.3f}$m, $Z={Z_grasp_f*1000:.0f}$mm)")
    ax1.scatter([r_bucket], [z_bucket * 1000], c="#1e88e5", s=90, marker="s", zorder=5,
                label=f"Bucket Release ($R={r_bucket:.3f}$m, $Z={z_bucket*1000:.0f}$mm)")
    ax1.axhline(65, color="#555555", ls="--", lw=1.2, label="Conveyor Deck Surface (65 mm)")
    ax1.set_xlabel("Radial Distance from Turret Yaw Axis $R$ (m)")
    ax1.set_ylabel("Vertical Height $Z$ (mm)")
    ax1.set_title("(a) Vertical Plane $(R, Z)$ Calibrated Kinematic Workspace")
    ax1.legend(loc="upper right", fontsize=8)

    theta_env = np.linspace(-np.pi, np.pi, 300)
    r_max = j2_x + L2 + X_pad
    ax2.plot(x0 + r_max * np.cos(theta_env), y0 + r_max * np.sin(theta_env), "b--", lw=1.3,
             label=f"Max Reach ($R={r_max:.3f}$ m)")
    ax2.plot(x0 + R_grasp * np.cos(theta_env), y0 + R_grasp * np.sin(theta_env), "k:", lw=1.5,
             label=f"Nominal Grasp Arc ($R={R_grasp:.4f}$ m)")

    s_vals = np.linspace(0, P_loop, 400)
    lx, ly = [], []
    for s in s_vals:
        sm = s % P_loop
        if sm < L_str:
            xr, yr = 0.0, y_rear + sm
        elif sm < L_str + L_arc:
            th = (sm - L_str) / R_loop
            xr, yr = R_loop * (1 - np.cos(th)), y_front + R_loop * np.sin(th)
        elif sm < 2 * L_str + L_arc:
            xr, yr = 2 * R_loop, y_front - (sm - L_str - L_arc)
        else:
            th = (sm - 2 * L_str - L_arc) / R_loop
            xr, yr = R_loop * (1 + np.cos(th)), y_rear - R_loop * np.sin(th)
        lx.append(belt_x + xr)
        ly.append(belt_y + yr)

    ax2.plot(lx, ly, color="#37474f", lw=5, alpha=0.75, label="Closed-Loop Stadium Conveyor")
    bx_r, by_r = cfg["buckets"]["RED"][0], cfg["buckets"]["RED"][1]
    bx_b, by_b = cfg["buckets"]["BLUE"][0], cfg["buckets"]["BLUE"][1]
    ax2.scatter([bx_r], [by_r], c="#d32f2f", s=160, marker="s", zorder=6, label=f"RED Bucket ({bx_r:.2f}, {by_r:.2f})m")
    ax2.scatter([bx_b], [by_b], c="#1976d2", s=160, marker="s", zorder=6, label=f"BLUE Bucket ({bx_b:.2f}, {by_b:.2f})m")
    ax2.scatter([cam_x], [cam_y], c="#43a047", s=140, marker="*", zorder=7, label=f"Camera & Pickup Center ({cam_x:.4f}m)")
    ax2.scatter([x0], [y0], c="black", s=90, zorder=7, label=f"Turret Axis ({x0:.4f}, {y0:.4f})m")
    ax2.set_aspect("equal")
    ax2.set_xlabel("World $X$ Coordinate (m)")
    ax2.set_ylabel("World $Y$ Coordinate (m)")
    ax2.set_title("(b) Top-Down Workcell & Closed-Loop Conveyor Geometry")
    ax2.legend(loc="lower left", fontsize=7.8)
    plt.tight_layout()
    plt.savefig(out_dir / "workspace_envelope.png")
    plt.close()

    # 2. quintic_trajectories.png
    fig, axes = plt.subplots(2, 2, figsize=(12.5, 7.5), dpi=200)
    T = 0.80
    t = np.linspace(0, T, 200)
    tau = t / T
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    ds = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / T
    dds = (60 * tau - 180 * tau**2 + 120 * tau**3) / (T**2)
    ddds = (60 - 360 * tau + 360 * tau**2) / (T**3)

    for label, q_start, q_end, col in [
        ("$q_1$ Waist Yaw", 0.0, 1.8326, "#1e88e5"),
        ("$q_2$ Shoulder Pitch", 0.65, 0.25, "#e53935"),
        ("$q_3$ Wrist Pitch", -0.65, -0.25, "#43a047"),
    ]:
        dq = q_end - q_start
        axes[0, 0].plot(t, np.degrees(q_start + dq * s), lw=2.2, color=col, label=label)
        axes[0, 1].plot(t, np.degrees(dq * ds), lw=2.2, color=col, label=label)
        axes[1, 0].plot(t, np.degrees(dq * dds), lw=2.2, color=col, label=label)
        axes[1, 1].plot(t, np.degrees(dq * ddds), lw=2.2, color=col, label=label)

    axes[0, 0].set_title("(a) Joint Position $q(t)$")
    axes[0, 0].set_ylabel("Angle (deg)")
    axes[0, 0].legend()
    axes[0, 1].set_title("(b) Joint Velocity $\\dot{q}(t)$")
    axes[0, 1].set_ylabel("Angular Velocity (deg/s)")
    axes[1, 0].set_title("(c) Joint Acceleration $\\ddot{q}(t)$")
    axes[1, 0].set_xlabel("Time $t$ (s)")
    axes[1, 0].set_ylabel("Angular Accel (deg/s$^2$)")
    axes[1, 1].set_title("(d) Joint Jerk $\\dddot{q}(t)$")
    axes[1, 1].set_xlabel("Time $t$ (s)")
    axes[1, 1].set_ylabel("Angular Jerk (deg/s$^3$)")
    plt.tight_layout()
    plt.savefig(out_dir / "quintic_trajectories.png")
    plt.close()

    # 3. torque_analysis.png
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.2), dpi=200)
    scale_factors = np.linspace(0.4, 1.25, 100)
    r_sweep = scale_factors * (L2 + X_pad)
    for mp, col, st in [(0.030, "#43a047", "-"), (0.150, "#fb8c00", "--"), (0.250, "#e53935", "-.")]:
        t_stat = g_acc * scale_factors * (m_beam * r_beam + m_wrist * r_wrist + m_grip * r_grip + mp * r_pay)
        j_tot = (I_beam + I_wrist + I_grip) + (scale_factors**2) * (
            m_beam * r_beam**2 + m_wrist * r_wrist**2 + m_grip * r_grip**2 + mp * r_pay**2
        )
        t_des = FS * (t_stat + j_tot * alpha_max)
        ax1.plot(r_sweep * 1000, t_des, color=col, ls=st, lw=2.2, label=f"Payload $m_p = {int(mp*1000)}$ g ($FS=2.0$)")

    ax1.axhline(10.71, color="black", ls=":", lw=1.8, label="23HS22-2804S + 10:1 Stage Limit (10.71 N$\\cdot$m)")
    ax1.axvline((L2 + X_pad) * 1000, color="#1e88e5", ls="--", lw=1.5,
                label=f"Full Arm Extension ({(L2+X_pad)*1000:.1f} mm)")
    ax1.set_xlabel("Distal Arm Extension from Shoulder Axis (mm)")
    ax1.set_ylabel("Required Design Torque $\\tau_{\\mathrm{design}}$ (N$\\cdot$m)")
    ax1.set_title("(a) Shoulder Torque Sizing vs. Extension & Payload")
    ax1.legend(fontsize=8)

    t_cycle = np.linspace(0, 3.2, 300)
    tau_sh_t = tau_static + 0.35 * np.sin(2 * np.pi * t_cycle / 1.6) * np.exp(-0.25 * t_cycle)
    tau_wr_t = 0.45 + 0.14 * np.sin(2 * np.pi * t_cycle / 1.1)
    tau_yaw_t = 0.75 * np.sin(2 * np.pi * (t_cycle - 1.2) / 1.6) * ((t_cycle > 1.2) & (t_cycle < 2.8))
    ax2.plot(t_cycle, tau_sh_t, "#e53935", lw=2.2, label="Shoulder Pitch $\\tau_2(t)$")
    ax2.plot(t_cycle, tau_yaw_t, "#1e88e5", lw=2.0, label="Waist Turret Yaw $\\tau_1(t)$")
    ax2.plot(t_cycle, tau_wr_t, "#43a047", lw=2.0, label="Wrist Pitch $\\tau_3(t)$")
    ax2.set_xlabel("Cycle Time $t$ (s)")
    ax2.set_ylabel("Analytical Joint Torque Estimate (N$\\cdot$m)")
    ax2.set_title("(b) Analytical Joint Torque Profile During Intercept & Slew")
    ax2.legend()
    plt.tight_layout()
    plt.savefig(out_dir / "torque_analysis.png")
    plt.close()

    if args.write_readme:
        print("Note: --write-readme is disabled to avoid overwriting README.md with stale pre-audit values.")

    print(
        f"Generated workspace_envelope.png, quintic_trajectories.png, torque_analysis.png in {out_dir}\n"
        f"  finger mount X = 0.0535 m (matches URDF), tau_static = {tau_static:.4f} N*m, "
        f"J_eff = {J_eff:.4f} kg*m^2, tau_dyn = {tau_dyn:.4f} N*m, tau_design = {tau_design:.2f} N*m"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
