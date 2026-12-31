#!/usr/bin/env python3
"""Core pure-Python kinematics, conveyor, vision, tracking, grasp & FSM modules.

Shared by `vision_sorting_cell.py`, `pick_and_place_demo.py`, and unit tests.
Zero ROS 2 imports so every algorithm can be unit-tested offline with pytest.
"""
from __future__ import annotations

import csv
import gzip
import json
import math
from collections import deque
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np

# ---------------------------------------------------------------------------
# Default calibrated constants matching kinematics_config.json / URDF / SDF
# ---------------------------------------------------------------------------
URDF_JOINT_LIMITS: Dict[str, Tuple[float, float]] = {
    "joint_1": (-math.pi, math.pi),
    "joint_2": (-1.20, 1.20),
    "joint_3": (-1.57, 1.57),
    "joint_4": (-math.pi, math.pi),
    "finger_left_joint": (-0.016, 0.018),
    "finger_right_joint": (-0.016, 0.018),
}

URDF_VELOCITY_LIMITS: Dict[str, float] = {
    "joint_1": 3.0,
    "joint_2": 3.0,
    "joint_3": 3.0,
    "joint_4": 3.0,
    "finger_left_joint": 0.12,
    "finger_right_joint": 0.12,
}

# Practical smooth velocity caps well below hard URDF limits for PD tracking.
DEFAULT_CONTROL_VEL_CAPS = np.array([1.8, 1.4, 1.4, 2.2], dtype=float)

TARGET_COLORS = ("RED", "BLUE")
DISTRACTOR_COLORS = ("YELLOW", "PURPLE", "ORANGE", "CYAN", "GREEN")
ALL_COLORS = TARGET_COLORS + DISTRACTOR_COLORS

# Workpiece geometry from sorting_cell.sdf: box 0.022 x 0.022 x 0.056 m resting on puck pad z=0.066 m
DECK_Z_M = 0.065
PUCK_PAD_TOP_Z_M = 0.066
BLOCK_WIDTH_M = 0.022
BLOCK_LENGTH_M = 0.056
BLOCK_UPRIGHT_TOP_Z_M = PUCK_PAD_TOP_Z_M + BLOCK_LENGTH_M  # 0.122 m
BLOCK_FALLEN_TOP_Z_M = PUCK_PAD_TOP_Z_M + BLOCK_WIDTH_M    # 0.088 m

CAMERA_WIDTH_DEFAULT = 320
CAMERA_HEIGHT_DEFAULT = 240


class IKReachabilityError(ValueError):
    """Raised when a requested pose violates joint limits or workspace reachability."""


class CameraFrameValidationError(ValueError):
    """Raised when an incoming camera frame fails encoding, shape, stride, or freshness checks."""


def load_kinematics_config(config_path: Optional[str | Path] = None) -> Dict[str, Any]:
    """Load `kinematics_config.json` from an explicit path, repo layout, or ament share dir."""
    candidates: List[Path] = []
    if config_path:
        candidates.append(Path(config_path))

    here = Path(__file__).resolve().parent
    candidates.extend([
        here.parent / "config" / "kinematics_config.json",
        here.parent.parent / "share" / "jork_arm_description" / "config" / "kinematics_config.json",
        here.parent / "share" / "jork_arm_description" / "config" / "kinematics_config.json",
        here / "kinematics_config.json",
        Path.cwd() / "src" / "jork_arm_description" / "config" / "kinematics_config.json",
    ])

    try:
        from ament_index_python.packages import get_package_share_directory

        share = Path(get_package_share_directory("jork_arm_description"))
        candidates.insert(0 if not config_path else 1, share / "config" / "kinematics_config.json")
    except Exception:
        pass

    for path in candidates:
        if path.is_file():
            with path.open("r", encoding="utf-8") as fh:
                return json.load(fh)

    raise FileNotFoundError(
        "Could not locate kinematics_config.json in any of: " + ", ".join(str(p) for p in candidates)
    )


# ---------------------------------------------------------------------------
# 1. Exact 4-DOF Manipulator Kinematics (matches jork_arm.urdf.xacro)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class IKResult:
    q: np.ndarray
    fk_xyz: np.ndarray
    requested_xyz: np.ndarray
    radial_error_m: float
    z_error_m: float
    position_error_m: float
    reachable: bool
    within_limits: bool
    reason: str = "ok"


class JorkKinematics:
    """Exact FK and validated constrained-pose analytical IK for `jork_arm`."""

    def __init__(self, cfg: Dict[str, Any]):
        self.x0 = float(cfg["x0"])
        self.y0 = float(cfg["y0"])
        self.j2_x = float(cfg["j2_x"])
        self.z_shoulder = float(cfg["Z_shoulder"])
        self.L2 = float(cfg["L2"])
        self.x_pad = float(cfg["X_pad"])
        self.z_pad = float(cfg["Z_pad"])
        self.r_grasp = float(cfg["R_grasp"])
        self.z_grasp_upright = float(cfg["Z_grasp_upright"])
        self.z_grasp_fallen = float(cfg["Z_grasp_fallen"])

        self.limits = np.array(
            [
                URDF_JOINT_LIMITS["joint_1"],
                URDF_JOINT_LIMITS["joint_2"],
                URDF_JOINT_LIMITS["joint_3"],
                URDF_JOINT_LIMITS["joint_4"],
            ],
            dtype=float,
        )
        self.finger_limits = URDF_JOINT_LIMITS["finger_left_joint"]

    def check_limits(self, q: Sequence[float]) -> Tuple[bool, str]:
        arr = np.asarray(q, dtype=float)
        if arr.shape != (4,) or not np.all(np.isfinite(arr)):
            return False, "Joint vector must be 4 finite floats"
        for idx, (lo, hi) in enumerate(self.limits):
            if arr[idx] < lo - 1e-9 or arr[idx] > hi + 1e-9:
                return False, f"joint_{idx + 1}={arr[idx]:.4f} rad outside [{lo:.4f}, {hi:.4f}]"
        return True, "ok"

    def clamp_finger(self, value: float) -> float:
        lo, hi = self.finger_limits
        return float(max(lo, min(hi, float(value))))

    def solve_fk(self, q: Sequence[float]) -> Tuple[np.ndarray, float]:
        """Return exact TCP world (x, y, z) and tool pitch (q2 + q3)."""
        q1, q2, q3, _q4 = (float(q[0]), float(q[1]), float(q[2]), float(q[3]))
        pitch = q2 + q3
        r_tcp = self.j2_x + self.L2 * math.cos(q2) + self.x_pad * math.cos(pitch)
        z_tcp = self.z_shoulder - self.L2 * math.sin(q2) - self.x_pad * math.sin(pitch) + self.z_pad
        x_tcp = self.x0 + r_tcp * math.cos(q1)
        y_tcp = self.y0 + r_tcp * math.sin(q1)
        return np.array([x_tcp, y_tcp, z_tcp], dtype=float), pitch

    def horizontal_radius_for_z(self, z_tcp: float) -> float:
        """Exact radial reach R(q2) under the horizontal-tool constraint q3 = -q2."""
        sin_q2 = (self.z_shoulder + self.z_pad - float(z_tcp)) / self.L2
        if abs(sin_q2) > 1.0:
            raise IKReachabilityError(f"z={z_tcp:.4f} m outside vertical span of link_arm_beam")
        q2 = math.asin(sin_q2)
        if q2 < self.limits[1, 0] or q2 > self.limits[1, 1]:
            raise IKReachabilityError(f"z={z_tcp:.4f} m requires joint_2={q2:.4f} rad outside limits")
        return self.j2_x + self.L2 * math.cos(q2) + self.x_pad

    def solve_ik(
        self,
        x: float,
        y: float,
        z_tcp: float,
        roll: float = 0.0,
        pitch: float = 0.0,
        strict_radial: bool = False,
        max_radial_error_m: float = 0.060,
    ) -> IKResult:
        """Solve constrained-pose analytical IK with explicit reachability & FK checks.

        Because `jork_arm` has 4 revolute DOF with one pitch beam (L2), fixing tool pitch
        couples radial reach R(q2) to height Z. We never silently clip `sin(q2)` to +/-0.85;
        instead we validate exact joint limits and report the true radial residual from FK.
        """
        req = np.array([float(x), float(y), float(z_tcp)], dtype=float)
        if not np.all(np.isfinite(req)):
            raise IKReachabilityError(f"Non-finite IK target: {req}")

        dx = req[0] - self.x0
        dy = req[1] - self.y0
        r_req = math.hypot(dx, dy)
        if r_req < 1e-6:
            raise IKReachabilityError("Target lies on turret yaw axis singularity (r ~ 0)")

        q1 = math.atan2(dy, dx)
        sin_arg = (self.z_shoulder + self.z_pad - self.x_pad * math.sin(pitch) - req[2]) / self.L2
        if abs(sin_arg) > 1.0:
            raise IKReachabilityError(
                f"Target z={req[2]:.4f} m unreachable (sin(q2)={sin_arg:.4f} outside [-1, 1])"
            )

        q2 = math.asin(sin_arg)
        q3 = float(pitch) - q2
        # Normalize wrist roll into [-pi, pi]
        q4 = (float(roll) + math.pi) % (2.0 * math.pi) - math.pi

        q = np.array([q1, q2, q3, q4], dtype=float)
        within_limits, limit_reason = self.check_limits(q)
        fk_xyz, _ = self.solve_fk(q)
        r_fk = math.hypot(fk_xyz[0] - self.x0, fk_xyz[1] - self.y0)
        radial_err = r_fk - r_req
        z_err = float(fk_xyz[2] - req[2])
        pos_err = float(np.linalg.norm(fk_xyz - req))

        reachable = within_limits and abs(z_err) <= 1e-4
        reason = limit_reason if not within_limits else "ok"

        if strict_radial and abs(radial_err) > max_radial_error_m:
            reachable = False
            reason = (
                f"4-DOF radial coupling residual {radial_err:+.4f} m exceeds "
                f"tolerance +/-{max_radial_error_m:.4f} m"
            )
            raise IKReachabilityError(reason)

        if not within_limits:
            raise IKReachabilityError(limit_reason)

        return IKResult(
            q=q,
            fk_xyz=fk_xyz,
            requested_xyz=req,
            radial_error_m=radial_err,
            z_error_m=z_err,
            position_error_m=pos_err,
            reachable=reachable,
            within_limits=within_limits,
            reason=reason,
        )


# ---------------------------------------------------------------------------
# 2. Fifth-Order Quintic Trajectory Planner (velocity-capped, closed-loop)
# ---------------------------------------------------------------------------
class QuinticPlanner:
    """C2 fifth-order polynomial time scaling seeded from measured joint state."""

    def __init__(self, vel_caps: Optional[np.ndarray] = None, finger_vel_cap: float = 0.09):
        self.vel_caps = np.asarray(
            DEFAULT_CONTROL_VEL_CAPS if vel_caps is None else vel_caps, dtype=float
        )
        self.finger_vel_cap = float(finger_vel_cap)

    @staticmethod
    def quintic_scalars(tau: float) -> Tuple[float, float, float]:
        """Return (s, ds/dtau, d2s/dtau2) clamped to tau in [0, 1]."""
        u = max(0.0, min(1.0, float(tau)))
        u2 = u * u
        u3 = u2 * u
        u4 = u3 * u
        u5 = u4 * u
        s = 10.0 * u3 - 15.0 * u4 + 6.0 * u5
        ds = 30.0 * u2 - 60.0 * u3 + 30.0 * u4
        dds = 60.0 * u - 180.0 * u2 + 120.0 * u3
        return s, ds, dds

    def minimum_duration(
        self,
        q_start: Sequence[float],
        q_target: Sequence[float],
        requested_duration: float,
    ) -> float:
        """Scale segment duration so peak quintic velocity (1.875 * |dq| / T) stays within caps."""
        start = np.asarray(q_start, dtype=float)
        target = np.asarray(q_target, dtype=float)
        min_t = max(0.05, float(requested_duration))
        peak_factor = 1.875  # max ds/dtau of 10u^3 - 15u^4 + 6u^5 occurs at u=0.5

        n_arm = min(4, len(start), len(target))
        for i in range(n_arm):
            dq = abs(float(target[i] - start[i]))
            if dq > 1e-6:
                min_t = max(min_t, peak_factor * dq / self.vel_caps[i])

        for i in range(4, min(6, len(start), len(target))):
            dq = abs(float(target[i] - start[i]))
            if dq > 1e-6:
                min_t = max(min_t, peak_factor * dq / self.finger_vel_cap)

        return min_t

    def sample(
        self,
        q_start: Sequence[float],
        q_target: Sequence[float],
        t: float,
        duration: float,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        start = np.asarray(q_start, dtype=float)
        target = np.asarray(q_target, dtype=float)
        T = max(1e-4, float(duration))
        s, ds, dds = self.quintic_scalars(t / T)
        dq = target - start
        return start + s * dq, (ds / T) * dq, (dds / (T * T)) * dq


# ---------------------------------------------------------------------------
# 3. Exact Closed-Loop Stadium Conveyor Kinematics
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class ConveyorPartConfig:
    part_id: int
    name: str
    puck_id: int
    color: str
    is_target: bool
    s0: float
    xr0: float
    yr0: float
    x0_world: float
    y0_world: float


class StadiumConveyor:
    """15-carrier closed-loop stadium conveyor matching `sorting_cell.sdf`."""

    def __init__(self, cfg: Dict[str, Any], max_slew_rate: float = 0.08):
        self.belt_x = float(cfg["belt_x"])
        self.belt_y = float(cfg["belt_y"])
        self.y_rear = float(cfg["y_rear"])
        self.y_front = float(cfg["y_front"])
        self.r_loop = float(cfg["R_loop"])
        self.l_straight = self.y_front - self.y_rear
        self.l_arc = math.pi * self.r_loop
        self.perimeter = 2.0 * self.l_straight + 2.0 * self.l_arc
        self.pickup_s = 0.0 - self.y_rear  # s where yr == 0.0 (camera & pickup center)

        self.max_slew_rate = float(max_slew_rate)
        self.target_speed = 0.0
        self.current_speed = 0.0
        self.loop_s = 0.0
        self.enabled = True

        self.parts: List[ConveyorPartConfig] = [
            ConveyorPartConfig(
                part_id=int(p["id"]),
                name=str(p["name"]),
                puck_id=int(p["puck_id"]),
                color=str(p["color"]).upper(),
                is_target=bool(p["is_target"]),
                s0=float(p["s0"]),
                xr0=float(p["xr0"]),
                yr0=float(p["yr0"]),
                x0_world=float(p["x0_world"]),
                y0_world=float(p["y0_world"]),
            )
            for p in cfg.get("parts", [])
        ]

    def set_target_speed(self, speed_m_s: float) -> None:
        self.target_speed = max(0.0, float(speed_m_s))

    def emergency_stop(self) -> None:
        self.enabled = False
        self.target_speed = 0.0
        self.current_speed = 0.0

    def stadium_rel_xy(self, s: float) -> Tuple[float, float]:
        """Relative `(xr, yr)` in conveyor_frame coordinates for arc length `s`."""
        sm = float(s) % self.perimeter
        if sm < self.l_straight:
            return 0.0, self.y_rear + sm
        if sm < self.l_straight + self.l_arc:
            th = (sm - self.l_straight) / self.r_loop
            return self.r_loop * (1.0 - math.cos(th)), self.y_front + self.r_loop * math.sin(th)
        if sm < 2.0 * self.l_straight + self.l_arc:
            return 2.0 * self.r_loop, self.y_front - (sm - self.l_straight - self.l_arc)
        th = (sm - 2.0 * self.l_straight - self.l_arc) / self.r_loop
        return self.r_loop * (1.0 + math.cos(th)), self.y_rear - self.r_loop * math.sin(th)

    def part_s(self, part: ConveyorPartConfig) -> float:
        return (part.s0 + self.loop_s) % self.perimeter

    def part_rel_xy(self, part: ConveyorPartConfig) -> Tuple[float, float]:
        return self.stadium_rel_xy(self.part_s(part))

    def part_world_xy(self, part: ConveyorPartConfig) -> Tuple[float, float]:
        xr, yr = self.part_rel_xy(part)
        return self.belt_x + xr, self.belt_y + yr

    def part_joint_offsets(self, part: ConveyorPartConfig) -> Tuple[float, float]:
        """Displacement `(cmd_x, cmd_y)` relative to SDF initial puck `<pose>` `(xr0, yr0)`."""
        xr, yr = self.part_rel_xy(part)
        return xr - part.xr0, yr - part.yr0

    def step(self, dt: float) -> float:
        if not self.enabled:
            return self.loop_s
        if dt < 0.0:
            raise RuntimeError(f"Negative conveyor clock delta detected: dt={dt:.6f}s")
        dt_clamped = min(0.1, float(dt))
        max_dv = self.max_slew_rate * dt_clamped
        err = self.target_speed - self.current_speed
        if abs(err) <= max_dv:
            self.current_speed = self.target_speed
        else:
            self.current_speed += math.copysign(max_dv, err)
        self.loop_s += self.current_speed * dt_clamped
        return self.loop_s

    def find_part_in_window(
        self,
        pending_ids: Sequence[int],
        s_before: float = 0.030,
        s_after: float = 0.030,
    ) -> Optional[ConveyorPartConfig]:
        """Return the pending workpiece closest to pickup center within `[pickup_s - s_before, pickup_s + s_after]`."""
        pending_set = set(pending_ids)
        best: Optional[ConveyorPartConfig] = None
        best_dist = float("inf")
        lo = self.pickup_s - s_before
        hi = self.pickup_s + s_after
        for p in self.parts:
            if p.part_id not in pending_set:
                continue
            s = self.part_s(p)
            if lo <= s <= hi:
                dist = abs(s - self.pickup_s)
                if dist < best_dist:
                    best_dist = dist
                    best = p
        return best


# ---------------------------------------------------------------------------
# 4. Calibrated Overhead Camera Vision Processor + 2D Kalman Tracker
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class VisionDetection:
    color: str
    pose_state: str  # "Upright" or "Tilted/Fallen"
    world_xy: Tuple[float, float]
    world_z_top: float
    pixel_uv: Tuple[float, float]
    pixel_area: int
    metric_major_m: float
    metric_minor_m: float
    aspect_ratio: float
    angle_rad: float
    bbox_uv: Tuple[int, int, int, int]  # (u_min, v_min, u_max, v_max)
    timestamp_sec: float


def rgb_to_hsv_np(rgb: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Vectorized RGB (uint8 [0..255]) -> OpenCV-scale HSV (H in [0,180), S,V in [0,255])."""
    arr = rgb.astype(np.float32) / 255.0
    r, g, b = arr[..., 0], arr[..., 1], arr[..., 2]
    cmax = np.maximum(np.maximum(r, g), b)
    cmin = np.minimum(np.minimum(r, g), b)
    delta = cmax - cmin

    h = np.zeros_like(cmax)
    nonzero = delta > 1e-6
    rmask = nonzero & (cmax == r)
    gmask = nonzero & (cmax == g)
    bmask = nonzero & (cmax == b)

    h[rmask] = (60.0 * (((g[rmask] - b[rmask]) / delta[rmask]) % 6.0))
    h[gmask] = (60.0 * (((b[gmask] - r[gmask]) / delta[gmask]) + 2.0))
    h[bmask] = (60.0 * (((r[bmask] - g[bmask]) / delta[bmask]) + 4.0))

    h_cv = (h / 2.0) % 180.0
    s = np.where(cmax > 1e-6, delta / np.maximum(cmax, 1e-6), 0.0) * 255.0
    v = cmax * 255.0
    return h_cv, s, v


def largest_connected_component(mask: np.ndarray) -> Optional[np.ndarray]:
    """Return boolean mask of the largest 4-connected foreground component.

    Uses OpenCV C++ `connectedComponentsWithStats` when available, with a
    pure-NumPy BFS fallback so offline environments without cv2 still work.
    """
    if not np.any(mask):
        return None
    try:
        import cv2

        num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(
            mask.astype(np.uint8), connectivity=4
        )
        if num_labels <= 1:
            return None
        best_label = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        return labels == best_label
    except Exception:
        pass

    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return None
    h, w = mask.shape
    visited = np.zeros((h, w), dtype=bool)
    best_coords: List[Tuple[int, int]] = []

    for y0, x0 in zip(ys.tolist(), xs.tolist()):
        if visited[y0, x0]:
            continue
        q: Deque[Tuple[int, int]] = deque([(y0, x0)])
        visited[y0, x0] = True
        comp: List[Tuple[int, int]] = []
        while q:
            cy, cx = q.popleft()
            comp.append((cy, cx))
            for ny, nx in ((cy - 1, cx), (cy + 1, cx), (cy, cx - 1), (cy, cx + 1)):
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not visited[ny, nx]:
                    visited[ny, nx] = True
                    q.append((ny, nx))
        if len(comp) > len(best_coords):
            best_coords = comp

    out = np.zeros((h, w), dtype=bool)
    if best_coords:
        rr = np.fromiter((p[0] for p in best_coords), dtype=np.int32)
        cc = np.fromiter((p[1] for p in best_coords), dtype=np.int32)
        out[rr, cc] = True
    return out


class VisionProcessor:
    """Calibrated overhead camera detector with two-pass height parallax correction.

    Matches `overhead_vision_sensor` in `sorting_cell.sdf`:
      pose = (cam_x, cam_y, cam_z, 0, +pi/2, 0)
      horizontal_fov = 0.70 rad, image = 320 x 240 R8G8B8
    """

    def __init__(
        self,
        cfg: Dict[str, Any],
        width: int = CAMERA_WIDTH_DEFAULT,
        height: int = CAMERA_HEIGHT_DEFAULT,
        max_frame_age_sec: float = 0.5,
        min_blob_pixels: int = 80,
    ):
        self.cam_x = float(cfg["cam_x"])
        self.cam_y = float(cfg["cam_y"])
        self.cam_z = float(cfg["cam_z"])
        self.fov_h = float(cfg["fov_h"])
        self.belt_x = float(cfg["belt_x"])
        self.width = int(width)
        self.height = int(height)
        self.cx = (self.width - 1) * 0.5
        self.cy = (self.height - 1) * 0.5
        self.fx = (self.width * 0.5) / math.tan(self.fov_h * 0.5)
        self.fy = self.fx  # square pixels in Gazebo camera
        self.max_frame_age_sec = float(max_frame_age_sec)
        self.min_blob_pixels = int(min_blob_pixels)

    def _update_intrinsics(self, width: int, height: int) -> None:
        if width != self.width or height != self.height:
            self.width = width
            self.height = height
            self.cx = (width - 1) * 0.5
            self.cy = (height - 1) * 0.5
            self.fx = (width * 0.5) / math.tan(self.fov_h * 0.5)
            self.fy = self.fx

    def project_world_to_pixel(self, x: float, y: float, z: float) -> Tuple[float, float]:
        """Exact pinhole projection for Gazebo RPY=(0, +pi/2, 0) downward camera."""
        d = self.cam_z - float(z)
        if d <= 1e-4:
            raise ValueError(f"Point z={z} is at or above camera z={self.cam_z}")
        u = self.cx - self.fx * (float(y) - self.cam_y) / d
        v = self.cy - self.fy * (float(x) - self.cam_x) / d
        return u, v

    def deproject_pixel_to_world(self, u: float, v: float, z_surface: float) -> Tuple[float, float]:
        """Exact back-projection of pixel `(u, v)` onto horizontal world plane `Z = z_surface`."""
        d = self.cam_z - float(z_surface)
        x = self.cam_x - ((float(v) - self.cy) / self.fy) * d
        y = self.cam_y - ((float(u) - self.cx) / self.fx) * d
        return x, y

    def decode_ros_image(
        self,
        data: bytes,
        width: int,
        height: int,
        step: int,
        encoding: str,
        timestamp_sec: float,
        now_sec: Optional[float] = None,
    ) -> np.ndarray:
        """Validate ROS Image metadata/stride/freshness and return `(H, W, 3)` uint8 RGB."""
        enc = str(encoding).lower()
        if enc not in ("rgb8", "bgr8"):
            raise CameraFrameValidationError(f"Unsupported image encoding: {encoding!r}")
        if width <= 0 or height <= 0:
            raise CameraFrameValidationError(f"Invalid image dimensions: {width}x{height}")
        if step < width * 3:
            raise CameraFrameValidationError(f"Invalid row stride step={step} < width*3={width * 3}")
        expected_bytes = height * step
        if len(data) < expected_bytes:
            raise CameraFrameValidationError(
                f"Truncated image buffer: got {len(data)} bytes, expected >= {expected_bytes}"
            )
        if now_sec is not None and timestamp_sec > 0.0:
            age = now_sec - timestamp_sec
            if age > self.max_frame_age_sec:
                raise CameraFrameValidationError(
                    f"Stale camera frame: age={age:.3f}s > max={self.max_frame_age_sec:.3f}s"
                )
            if age < -self.max_frame_age_sec:
                raise CameraFrameValidationError(f"Future-stamped camera frame: age={age:.3f}s")

        raw = np.frombuffer(data, dtype=np.uint8, count=expected_bytes).reshape((height, step))
        img = raw[:, : width * 3].reshape((height, width, 3))
        if enc == "bgr8":
            img = img[:, :, ::-1]
        self._update_intrinsics(width, height)
        return np.ascontiguousarray(img)

    @staticmethod
    def _color_masks(rgb: np.ndarray) -> Dict[str, np.ndarray]:
        """Hybrid HSV + RGB saturation masks calibrated for Gazebo block materials."""
        h, s, v = rgb_to_hsv_np(rgb)
        r = rgb[..., 0].astype(np.int16)
        g = rgb[..., 1].astype(np.int16)
        b = rgb[..., 2].astype(np.int16)
        vivid = (s >= 115.0) & (v >= 110.0)

        return {
            "RED": vivid & ((h <= 10.0) | (h >= 168.0)) & (r > g + 60) & (r > b + 60),
            "ORANGE": vivid & (h > 10.0) & (h <= 22.0) & (r > 150) & (g > 60) & (b < 80),
            "YELLOW": vivid & (h > 22.0) & (h <= 38.0) & (r > 150) & (g > 150) & (b < 95),
            "GREEN": vivid & (h > 38.0) & (h <= 80.0) & (g > r + 45) & (g > b + 40),
            "CYAN": vivid & (h > 80.0) & (h <= 102.0) & (g > 140) & (b > 140) & (r < 90),
            "BLUE": vivid & (h > 102.0) & (h <= 135.0) & (b > r + 55) & (b > g + 35),
            "PURPLE": vivid & (h > 135.0) & (h < 168.0) & (r > 95) & (b > 125) & (g < 95),
        }

    def _classify_blob(
        self,
        color: str,
        comp_mask: np.ndarray,
        timestamp_sec: float,
    ) -> VisionDetection:
        ys, xs = np.nonzero(comp_mask)
        n_px = int(len(xs))
        u_mean = float(xs.mean())
        v_mean = float(ys.mean())

        # Pass 1: estimate metric footprint assuming upright top plane (z_top = 0.122 m).
        xs_m, ys_m = self._deproject_arrays(xs, ys, BLOCK_UPRIGHT_TOP_Z_M)
        major_m, minor_m, angle_rad = self._pca_extents(xs_m, ys_m)
        aspect = major_m / max(minor_m, 1e-4)

        # Upright 22x22 mm block -> ~260 px, aspect ~1.0, major ~22 mm.
        # Fallen 22x56 mm block -> ~593 px (even at z_top=0.088 m), aspect ~2.55, major ~56 mm.
        is_fallen = (aspect >= 1.55) or (major_m >= 0.036) or (n_px >= 420)
        pose_state = "Tilted/Fallen" if is_fallen else "Upright"
        z_top = BLOCK_FALLEN_TOP_Z_M if is_fallen else BLOCK_UPRIGHT_TOP_Z_M

        # Pass 2: re-project centroid & metric geometry on the true top surface plane to remove parallax bias.
        wx, wy = self.deproject_pixel_to_world(u_mean, v_mean, z_top)
        xs_m2, ys_m2 = self._deproject_arrays(xs, ys, z_top)
        major_m2, minor_m2, angle_rad2 = self._pca_extents(xs_m2, ys_m2)

        bbox = (int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max()))
        return VisionDetection(
            color=color,
            pose_state=pose_state,
            world_xy=(wx, wy),
            world_z_top=z_top,
            pixel_uv=(u_mean, v_mean),
            pixel_area=n_px,
            metric_major_m=major_m2,
            metric_minor_m=minor_m2,
            aspect_ratio=major_m2 / max(minor_m2, 1e-4),
            angle_rad=angle_rad2 if is_fallen else 0.0,
            bbox_uv=bbox,
            timestamp_sec=timestamp_sec,
        )

    def _deproject_arrays(
        self, xs: np.ndarray, ys: np.ndarray, z_surface: float
    ) -> Tuple[np.ndarray, np.ndarray]:
        d = self.cam_z - float(z_surface)
        wx = self.cam_x - ((ys.astype(np.float64) - self.cy) / self.fy) * d
        wy = self.cam_y - ((xs.astype(np.float64) - self.cx) / self.fx) * d
        return wx, wy

    @staticmethod
    def _pca_extents(xs_m: np.ndarray, ys_m: np.ndarray) -> Tuple[float, float, float]:
        """Compute metric oriented extents & principal axis angle using PCA eigenvalues."""
        xc = xs_m - xs_m.mean()
        yc = ys_m - ys_m.mean()
        if len(xs_m) < 4:
            return 0.0, 0.0, 0.0
        cov = np.cov(np.vstack([xc, yc]))
        vals, vecs = np.linalg.eigh(cov)
        order = np.argsort(vals)[::-1]
        v_max = vecs[:, order[0]]
        angle = math.atan2(float(v_max[1]), float(v_max[0]))
        # Rotate points into principal axes to get exact oriented bounding-box lengths.
        c, s = math.cos(-angle), math.sin(-angle)
        u_rot = c * xc - s * yc
        v_rot = s * xc + c * yc
        major = float(u_rot.max() - u_rot.min())
        minor = float(v_rot.max() - v_rot.min())
        # Normalize angle to [-pi/2, pi/2] (symmetric parallel-jaw grasp).
        if angle > 0.5 * math.pi:
            angle -= math.pi
        elif angle < -0.5 * math.pi:
            angle += math.pi
        return max(major, minor), min(major, minor), angle

    def detect_all(
        self,
        rgb: np.ndarray,
        timestamp_sec: float = 0.0,
        lane_half_width_m: float = 0.060,
        y_window_m: Tuple[float, float] = (-0.16, 0.16),
    ) -> List[VisionDetection]:
        """Detect all coloured workpieces inside the active conveyor camera strip."""
        if rgb.ndim != 3 or rgb.shape[2] != 3:
            raise CameraFrameValidationError(f"Expected (H, W, 3) RGB image, got shape {rgb.shape}")
        h, w, _ = rgb.shape
        self._update_intrinsics(w, h)

        # Restrict ROI to the active conveyor strip (eliminates return lane & bucket false positives).
        u_lo, v_hi = self.project_world_to_pixel(self.belt_x - lane_half_width_m, y_window_m[1], BLOCK_FALLEN_TOP_Z_M)
        u_hi, v_lo = self.project_world_to_pixel(self.belt_x + lane_half_width_m, y_window_m[0], BLOCK_FALLEN_TOP_Z_M)
        x0 = max(0, int(math.floor(min(u_lo, u_hi))))
        x1 = min(w, int(math.ceil(max(u_lo, u_hi))))
        y0 = max(0, int(math.floor(min(v_lo, v_hi))))
        y1 = min(h, int(math.ceil(max(v_lo, v_hi))))

        roi_mask = np.zeros((h, w), dtype=bool)
        roi_mask[y0:y1, x0:x1] = True

        masks = self._color_masks(rgb)
        detections: List[VisionDetection] = []
        for color in ALL_COLORS:
            masked = masks[color] & roi_mask
            if int(masked.sum()) < self.min_blob_pixels:
                continue
            comp = largest_connected_component(masked)
            if comp is None or int(comp.sum()) < self.min_blob_pixels:
                continue
            det = self._classify_blob(color, comp, timestamp_sec)
            detections.append(det)

        detections.sort(key=lambda d: abs(d.world_xy[1]))
        return detections

    def detect_closest(
        self,
        rgb: np.ndarray,
        timestamp_sec: float = 0.0,
        lane_half_width_m: float = 0.060,
        y_window_m: Tuple[float, float] = (-0.12, 0.12),
    ) -> Optional[VisionDetection]:
        dets = self.detect_all(rgb, timestamp_sec, lane_half_width_m, y_window_m)
        return dets[0] if dets else None


class WorkpieceKalmanTracker:
    """2D constant-velocity Kalman filter tracking a workpiece `(x, y, vx, vy)` across frames."""

    def __init__(self, process_var: float = 1e-4, meas_var: float = 1e-5):
        self.process_var = float(process_var)
        self.meas_var = float(meas_var)
        self.x: Optional[np.ndarray] = None  # [x, y, vx, vy]
        self.P: np.ndarray = np.eye(4, dtype=float) * 1e-3
        self.last_t: Optional[float] = None
        self.last_meas_t: Optional[float] = None
        self.last_meas_xy: Optional[Tuple[float, float]] = None
        self.last_color: Optional[str] = None
        self.last_pose_state: str = "Upright"
        self.last_angle_rad: float = 0.0
        self.updates: int = 0

    def reset(self) -> None:
        self.x = None
        self.P = np.eye(4, dtype=float) * 1e-3
        self.last_t = None
        self.last_meas_t = None
        self.last_meas_xy = None
        self.last_color = None
        self.updates = 0

    def measurement_age(self, t_sec: float) -> float:
        if self.last_meas_t is None:
            return float("inf")
        return float(t_sec) - self.last_meas_t

    def set_velocity_hint(self, vx: float, vy: float) -> None:
        if self.x is not None:
            self.x[2] = float(vx)
            self.x[3] = float(vy)

    def peek_predict(self, t_sec: float) -> Optional[Tuple[float, float]]:
        """Non-mutating constant-velocity position estimate at `t_sec`."""
        if self.x is None or self.last_t is None:
            return None
        dt = max(0.0, float(t_sec) - self.last_t)
        return float(self.x[0] + self.x[2] * dt), float(self.x[1] + self.x[3] * dt)

    def extrapolate_from_measurement(
        self, t_sec: float, vx: float, vy: float
    ) -> Optional[Tuple[float, float]]:
        """Propagate the latest real camera measurement using known conveyor velocity."""
        if self.last_meas_xy is None or self.last_meas_t is None:
            return None
        dt = max(0.0, float(t_sec) - self.last_meas_t)
        return (
            float(self.last_meas_xy[0] + float(vx) * dt),
            float(self.last_meas_xy[1] + float(vy) * dt),
        )

    def predict(self, t_sec: float) -> Optional[Tuple[float, float]]:
        if self.x is None or self.last_t is None:
            return None
        dt = max(0.0, float(t_sec) - self.last_t)
        if dt > 0.0:
            F = np.array(
                [
                    [1.0, 0.0, dt, 0.0],
                    [0.0, 1.0, 0.0, dt],
                    [0.0, 0.0, 1.0, 0.0],
                    [0.0, 0.0, 0.0, 1.0],
                ],
                dtype=float,
            )
            Q = np.eye(4, dtype=float) * (self.process_var * max(dt, 1e-3))
            self.x = F @ self.x
            self.P = F @ self.P @ F.T + Q
            self.last_t = float(t_sec)
        return float(self.x[0]), float(self.x[1])

    def update(self, det: VisionDetection, initial_vy: float = 0.042) -> Tuple[float, float]:
        z = np.array([det.world_xy[0], det.world_xy[1]], dtype=float)
        if self.x is None or self.last_t is None or (det.color != self.last_color):
            self.x = np.array([z[0], z[1], 0.0, initial_vy], dtype=float)
            self.P = np.diag([1e-4, 1e-4, 1e-3, 1e-3])
            self.last_t = float(det.timestamp_sec)
            self.last_meas_t = float(det.timestamp_sec)
            self.last_meas_xy = (float(z[0]), float(z[1]))
            self.last_color = det.color
            self.last_pose_state = det.pose_state
            self.last_angle_rad = det.angle_rad
            self.updates = 1
            return float(z[0]), float(z[1])

        if self.last_meas_t is not None and float(det.timestamp_sec) < self.last_meas_t - 1e-6:
            return float(self.x[0]), float(self.x[1])

        self.predict(det.timestamp_sec)
        H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]], dtype=float)
        R = np.eye(2, dtype=float) * self.meas_var
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        I = np.eye(4, dtype=float)
        self.P = (I - K @ H) @ self.P
        self.last_meas_t = float(det.timestamp_sec)
        self.last_meas_xy = (float(z[0]), float(z[1]))
        self.last_pose_state = det.pose_state
        self.last_angle_rad = det.angle_rad
        self.updates += 1
        return float(self.x[0]), float(self.x[1])


# ---------------------------------------------------------------------------
# 5. Grasp Diagnostics & Deterministic Safety Sorting State Machine
# ---------------------------------------------------------------------------
class GraspStatus(str, Enum):
    OBJECT_PRESENT = "object_present"
    EMPTY_CLOSE = "empty_close"
    STILL_MOVING = "still_moving"


@dataclass(frozen=True)
class GraspCheckResult:
    status: GraspStatus
    finger_left_m: float
    finger_right_m: float
    finger_speed_mps: float
    object_detected: bool
    transport_mode: str  # "detachable_joint" or "contact_only"
    reason: str


class GraspEvaluator:
    """Honest finger-settling grasp check (never hides empty close behind weld flag)."""

    def __init__(
        self,
        empty_close_threshold_m: float = -0.0075,
        settled_vel_mps: float = 0.006,
    ):
        self.empty_close_threshold_m = float(empty_close_threshold_m)
        self.settled_vel_mps = float(settled_vel_mps)

    def evaluate(
        self,
        finger_left_m: float,
        finger_right_m: float,
        finger_left_vel_mps: float = 0.0,
        finger_right_vel_mps: float = 0.0,
        transport_mode: str = "detachable_joint",
    ) -> GraspCheckResult:
        speed = max(abs(float(finger_left_vel_mps)), abs(float(finger_right_vel_mps)))
        if speed > self.settled_vel_mps:
            return GraspCheckResult(
                status=GraspStatus.STILL_MOVING,
                finger_left_m=float(finger_left_m),
                finger_right_m=float(finger_right_m),
                finger_speed_mps=speed,
                object_detected=False,
                transport_mode=transport_mode,
                reason=f"Fingers still closing (max |v|={speed:.4f} m/s > {self.settled_vel_mps:.4f})",
            )

        both_empty = (
            float(finger_left_m) <= self.empty_close_threshold_m
            and float(finger_right_m) <= self.empty_close_threshold_m
        )
        if both_empty:
            return GraspCheckResult(
                status=GraspStatus.EMPTY_CLOSE,
                finger_left_m=float(finger_left_m),
                finger_right_m=float(finger_right_m),
                finger_speed_mps=speed,
                object_detected=False,
                transport_mode=transport_mode,
                reason=(
                    f"Both fingers closed past empty threshold {self.empty_close_threshold_m:.4f} m "
                    f"(L={finger_left_m:.4f}, R={finger_right_m:.4f})"
                ),
            )

        return GraspCheckResult(
            status=GraspStatus.OBJECT_PRESENT,
            finger_left_m=float(finger_left_m),
            finger_right_m=float(finger_right_m),
            finger_speed_mps=speed,
            object_detected=True,
            transport_mode=transport_mode,
            reason=f"Fingers settled on workpiece (L={finger_left_m:.4f} m, R={finger_right_m:.4f} m)",
        )


class SortingStage(str, Enum):
    IDLE = "IDLE"
    APPROACH = "APPROACH"
    GRASP_CLOSE = "GRASP_CLOSE"
    GRASP_VERIFY = "GRASP_VERIFY"
    LIFT = "LIFT"
    TRANSPORT = "TRANSPORT"
    DROP_CHECK = "DROP_CHECK"
    RELEASE = "RELEASE"
    RETRACT = "RETRACT"
    COMPLETE = "COMPLETE"
    SKIP_RECOVERY = "SKIP_RECOVERY"
    SAFE_ABORT = "SAFE_ABORT"


@dataclass
class SafetyFSMState:
    stage: SortingStage = SortingStage.IDLE
    arrival_retries: int = 0
    release_retries: int = 0
    faults: List[str] = field(default_factory=list)


class SafetySortingFSM:
    """Deterministic safety state machine preventing premature release or runaway retries."""

    def __init__(self, max_arrival_retries: int = 2, max_release_retries: int = 2):
        self.max_arrival_retries = int(max_arrival_retries)
        self.max_release_retries = int(max_release_retries)
        self.state = SafetyFSMState()

    def start_cycle(self) -> SortingStage:
        self.state = SafetyFSMState(stage=SortingStage.APPROACH)
        return self.state.stage

    def on_grasp_verified(self, grasp_ok: bool) -> SortingStage:
        if grasp_ok:
            self.state.stage = SortingStage.LIFT
        else:
            self.state.faults.append("Grasp verification failed")
            self.state.stage = SortingStage.SKIP_RECOVERY
        return self.state.stage

    def on_drop_arrival_check(self, arrived: bool, joint_error_rad: float) -> SortingStage:
        if arrived:
            self.state.stage = SortingStage.RELEASE
            return self.state.stage
        self.state.arrival_retries += 1
        if self.state.arrival_retries <= self.max_arrival_retries:
            self.state.faults.append(
                f"Drop-pose error {joint_error_rad:.4f} rad; retry {self.state.arrival_retries}/{self.max_arrival_retries}"
            )
            self.state.stage = SortingStage.DROP_CHECK
            return self.state.stage
        self.state.faults.append(
            f"Drop-pose failed after {self.max_arrival_retries} retries ({joint_error_rad:.4f} rad); refusing release"
        )
        self.state.stage = SortingStage.SAFE_ABORT
        return self.state.stage

    def on_release_result(self, released: bool) -> SortingStage:
        if released:
            self.state.stage = SortingStage.RETRACT
            return self.state.stage
        self.state.release_retries += 1
        if self.state.release_retries <= self.max_release_retries:
            self.state.faults.append(
                f"Release unconfirmed; retry {self.state.release_retries}/{self.max_release_retries}"
            )
            self.state.stage = SortingStage.RELEASE
            return self.state.stage
        self.state.faults.append(f"Release failed after {self.max_release_retries} retries")
        self.state.stage = SortingStage.SAFE_ABORT
        return self.state.stage

    def on_retract_done(self) -> SortingStage:
        self.state.stage = SortingStage.COMPLETE
        return self.state.stage


# ---------------------------------------------------------------------------
# 6. Audit Telemetry Recorder (matches tools/analyze_audit.py schema)
# ---------------------------------------------------------------------------
class AuditRecorder:
    """Writes structured telemetry compatible with `tools/analyze_audit.py`."""

    JOINT_NAMES = (
        "joint_1",
        "joint_2",
        "joint_3",
        "joint_4",
        "finger_left_joint",
        "finger_right_joint",
    )

    def __init__(self, out_dir: Path, run_id: str, cfg: Dict[str, Any]):
        self.out_dir = Path(out_dir) / run_id
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.run_id = run_id
        self.cfg = cfg

        self._phase_fh = (self.out_dir / "phase_events.csv").open("w", newline="", encoding="utf-8")
        self._phase_w = csv.writer(self._phase_fh)
        self._phase_w.writerow(["wall_time_s", "sim_time_s", "phase", "event", "part_id", "details"])

        self._motion_fh = gzip.open(self.out_dir / "motion_tracking.csv.gz", "wt", newline="", encoding="utf-8")
        self._motion_w = csv.writer(self._motion_fh)
        m_hdr = ["wall_time_s", "sim_time_s", "phase"]
        for j in self.JOINT_NAMES:
            m_hdr.extend([f"cmd_{j}", f"actual_{j}", f"error_{j}"])
        self._motion_w.writerow(m_hdr)

        self._js_fh = gzip.open(self.out_dir / "joint_state_telemetry.csv.gz", "wt", newline="", encoding="utf-8")
        self._js_w = csv.writer(self._js_fh)
        self._js_w.writerow(["wall_time_s", "sim_time_s", *self.JOINT_NAMES])

        self._conv_fh = gzip.open(self.out_dir / "conveyor_path_commands.csv.gz", "wt", newline="", encoding="utf-8")
        self._conv_w = csv.writer(self._conv_fh)
        c_hdr = ["wall_time_s", "sim_time_s", "loop_s_m", "belt_speed_slewed_m_s", "belt_speed_target_m_s"]
        for pid in range(1, 16):
            c_hdr.extend([
                f"puck_{pid:02d}_path_x_m",
                f"puck_{pid:02d}_path_y_m",
                f"puck_{pid:02d}_cmd_offset_x_m",
                f"puck_{pid:02d}_cmd_offset_y_m",
            ])
        self._conv_w.writerow(c_hdr)

        self.max_abs_err: Dict[str, float] = {j: 0.0 for j in self.JOINT_NAMES}
        self.phase_event_count = 0
        self.motion_sample_count = 0
        self.joint_state_sample_count = 0
        self.conveyor_path_sample_count = 0

    def log_phase(
        self,
        wall_s: float,
        sim_s: float,
        phase: str,
        event: str,
        part_id: Optional[int] = None,
        details: Optional[Dict[str, Any]] = None,
    ) -> None:
        self._phase_w.writerow([
            wall_s,
            sim_s,
            phase,
            event,
            "" if part_id is None else int(part_id),
            json.dumps(details or {}, sort_keys=True),
        ])
        self.phase_event_count += 1

    def log_motion(
        self,
        wall_s: float,
        sim_s: float,
        phase: str,
        cmd: Sequence[float],
        actual: Sequence[float],
    ) -> None:
        row: List[Any] = [wall_s, sim_s, phase]
        for j, c, a in zip(self.JOINT_NAMES, cmd, actual):
            err = float(a) - float(c)
            self.max_abs_err[j] = max(self.max_abs_err[j], abs(err))
            row.extend([float(c), float(a), err])
        self._motion_w.writerow(row)
        self.motion_sample_count += 1

    def log_joint_state(self, wall_s: float, sim_s: float, actual: Sequence[float]) -> None:
        self._js_w.writerow([wall_s, sim_s, *(float(v) for v in actual)])
        self.joint_state_sample_count += 1

    def log_conveyor(
        self,
        wall_s: float,
        sim_s: float,
        conv: StadiumConveyor,
    ) -> None:
        row: List[Any] = [wall_s, sim_s, conv.loop_s, conv.current_speed, conv.target_speed]
        for p in sorted(conv.parts, key=lambda item: item.puck_id):
            xr, yr = conv.part_rel_xy(p)
            dx, dy = conv.part_joint_offsets(p)
            row.extend([xr, yr, dx, dy])
        self._conv_w.writerow(row)
        self.conveyor_path_sample_count += 1

    def finalize(
        self,
        part_results: List[Dict[str, Any]],
        wall_elapsed_s: float,
        sim_elapsed_s: float,
        status: str = "completed",
        limits: Optional[List[str]] = None,
    ) -> Path:
        summary_cfg = {k: v for k, v in self.cfg.items() if k not in ("parts", "buckets")}
        summary = {
            "run_id": self.run_id,
            "status": status,
            "wall_elapsed_s": wall_elapsed_s,
            "sim_elapsed_s": sim_elapsed_s,
            "phase_event_count": self.phase_event_count,
            "motion_sample_count": self.motion_sample_count,
            "joint_state_sample_count": self.joint_state_sample_count,
            "conveyor_path_sample_count": self.conveyor_path_sample_count,
            "max_absolute_tracking_error": self.max_abs_err,
            "configuration": summary_cfg,
            "part_results": part_results,
            "limits": limits
            or [
                "Transport uses Gazebo DetachableJoint when enabled, not pure frictional Fin Ray contact.",
                "Release confirmation does not yet independently verify 3D bucket occupancy.",
                "Tracking errors are command-versus-joint-state differences, not measured motor torque.",
            ],
        }
        summary_path = self.out_dir / "run_summary.json"
        with summary_path.open("w", encoding="utf-8") as fh:
            json.dump(summary, fh, indent=2, sort_keys=True)
        self.close()
        return summary_path

    def close(self) -> None:
        for fh in (self._phase_fh, self._motion_fh, self._js_fh, self._conv_fh):
            try:
                fh.close()
            except Exception:
                pass
