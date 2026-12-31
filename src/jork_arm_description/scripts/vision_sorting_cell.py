#!/usr/bin/env python3
"""Vision-Guided 4-DOF Robotic Sorting Cell Controller (`vision_sorting_cell.py`).

Replaces the broken generator-wrapped script with a cohesive ROS 2 Jazzy node
aligned with `jork_arm.urdf.xacro`, `sorting_cell.sdf`, `kinematics_config.json`,
`gazebo.launch.py`, and `rviz/view_arm.rviz`:
- Uses exact `joint_1..joint_4`, `finger_left`/`finger_right`, and `puck_1..15` topics.
- Uses `std_msgs/msg/Empty` bridged attach/detach topics (optional `--use-gz-cli` fallback).
- Enables `use_sim_time=True` consistently across control, vision, conveyor, and telemetry.
- Uses calibrated HSV+RGB segmentation, two-pass height-aware back-projection, PCA metric
  pose classification, and a 2D Kalman tracker across frames.
- Camera-primary classification by default (`allow_metadata_fallback=False`).
- Velocity-capped quintic trajectories seeded from measured `/joint_states`.
- Finger-settling grasp evaluation (no silent `held = welded` override).
- Deterministic safety FSM verifying drop-pose arrival before opening jaws/detaching.
- Publishes RViz `/sorting_cell/markers` and `/vision/annotated_image`.
- Managed ROS 2 conveyor timer with traceback logging, audit fault capture, and safe stop.
"""
from __future__ import annotations

import argparse
import math
import subprocess
import sys
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

# Support direct execution, ROS 2 lib install, and pytest imports.
_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from sorting_core import (  # noqa: E402
    ALL_COLORS,
    BLOCK_FALLEN_TOP_Z_M,
    BLOCK_UPRIGHT_TOP_Z_M,
    TARGET_COLORS,
    AuditRecorder,
    CameraFrameValidationError,
    ConveyorPartConfig,
    GraspEvaluator,
    GraspStatus,
    IKReachabilityError,
    JorkKinematics,
    QuinticPlanner,
    SafetySortingFSM,
    SortingStage,
    StadiumConveyor,
    VisionDetection,
    VisionProcessor,
    WorkpieceKalmanTracker,
    load_kinematics_config,
)

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import Empty, Float64, String
    from visualization_msgs.msg import Marker, MarkerArray

    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False
    Node = object  # type: ignore[assignment,misc]

COLOR_BGR = {
    "RED": (20, 20, 240),
    "BLUE": (240, 80, 20),
    "YELLOW": (20, 225, 240),
    "PURPLE": (220, 40, 190),
    "ORANGE": (20, 130, 245),
    "CYAN": (235, 225, 20),
    "GREEN": (40, 220, 40),
}

READY_POSE = np.array([-0.55, -0.30, 0.30, 0.0, 0.016, 0.016], dtype=float)
CRUISE_SPEED_MPS = 0.042
GRASP_SPEED_MPS = 0.006
TRANSPORT_SPEED_MPS = 0.016
END_SPEED_MPS = 0.055


def _draw_overlay_rgb(rgb: np.ndarray, det: Optional[VisionDetection]) -> np.ndarray:
    """Draw bounding box, centroid, and label onto an RGB image copy without requiring cv2."""
    out = rgb.copy()
    h, w, _ = out.shape
    cx, cy = w // 2, h // 2
    # Center crosshair
    out[max(0, cy - 6) : min(h, cy + 7), cx] = (255, 255, 255)
    out[cy, max(0, cx - 6) : min(w, cx + 7)] = (255, 255, 255)
    if det is None:
        return out
    u0, v0, u1, v1 = det.bbox_uv
    u0, v0 = max(0, u0), max(0, v0)
    u1, v1 = min(w - 1, u1), min(h - 1, v1)
    bgr = COLOR_BGR.get(det.color, (255, 255, 255))
    col = (bgr[2], bgr[1], bgr[0])
    out[v0, u0 : u1 + 1] = col
    out[v1, u0 : u1 + 1] = col
    out[v0 : v1 + 1, u0] = col
    out[v0 : v1 + 1, u1] = col
    # Optional OpenCV label text when installed
    try:
        import cv2

        label = f"{det.color} ({det.pose_state}) {math.degrees(det.angle_rad):+.0f}deg"
        cv2.putText(out, label, (u0, max(12, v0 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.38, col, 1)
    except Exception:
        pass
    return out


class VisionSortingCell(Node if ROS2_AVAILABLE else object):  # type: ignore[misc]
    """ROS 2 Jazzy controller for the 4-DOF vision-guided sorting cell."""

    def __init__(
        self,
        config_path: Optional[str] = None,
        allow_metadata_fallback: bool = False,
        dry_run: bool = False,
        use_gz_cli: bool = False,
        record_audit: bool = False,
        audit_dir: Optional[str] = None,
        standalone_mode: bool = False,
    ):
        self.standalone_mode = standalone_mode or (not ROS2_AVAILABLE)
        self.allow_metadata_fallback = bool(allow_metadata_fallback)
        self.dry_run = bool(dry_run)
        self.use_gz_cli = bool(use_gz_cli)
        self.record_audit = bool(record_audit)

        if not self.standalone_mode:
            super().__init__(
                "vision_sorting_cell",
                parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
            )
            self.declare_parameter("allow_metadata_fallback", self.allow_metadata_fallback)
            self.declare_parameter("dry_run", self.dry_run)
            self.declare_parameter("use_gz_cli", self.use_gz_cli)
            self.allow_metadata_fallback = bool(self.get_parameter("allow_metadata_fallback").value)
            self.dry_run = bool(self.get_parameter("dry_run").value)
            self.use_gz_cli = bool(self.get_parameter("use_gz_cli").value)

        self.cfg = load_kinematics_config(config_path)
        self.kin = JorkKinematics(self.cfg)
        self.planner = QuinticPlanner()
        self.conveyor = StadiumConveyor(self.cfg)
        self.vision = VisionProcessor(self.cfg)
        self.tracker = WorkpieceKalmanTracker()
        self.grasp_eval = GraspEvaluator()
        self.fsm = SafetySortingFSM(max_arrival_retries=2, max_release_retries=2)
        self.buckets: Dict[str, List[float]] = {
            k.upper(): [float(v) for v in val] for k, val in self.cfg["buckets"].items()
        }

        # State vectors: [joint_1, joint_2, joint_3, joint_4, finger_left_joint, finger_right_joint]
        self.q_cmd = READY_POSE.copy()
        self.q_meas = np.zeros(6, dtype=float)
        self.dq_meas = np.zeros(6, dtype=float)
        self.joint_state_received = False

        # Camera frame cache
        self.latest_rgb: Optional[np.ndarray] = None
        self.latest_frame_time: float = 0.0
        self.latest_detection: Optional[VisionDetection] = None
        self.detection_history: List[VisionDetection] = []

        # Bookkeeping & fault logging
        self.pending_ids: List[int] = [p.part_id for p in sorted(self.conveyor.parts, key=lambda x: x.s0)]
        self.part_results: List[Dict[str, Any]] = []
        self.audit_fault_log: List[Dict[str, Any]] = []
        self.bucket_drop_counts: Dict[str, int] = {k: 0 for k in self.buckets}
        self.last_belt_time_sec: Optional[float] = None
        self.run_wall_start = time.monotonic()
        self.run_sim_start = 0.0
        self.active_phase = "idle"
        self.active_part_id: Optional[int] = None
        self.belt_enabled_for_run: bool = self.standalone_mode
        self.startup_detach_done: bool = self.standalone_mode or self.dry_run
        self.part_weld_state: Dict[int, str] = {}
        self.part_weld_state_seq: Dict[int, int] = {}
        self.part_weld_state_any_received: bool = False
        self._warned_no_weld_state_topic: bool = False
        self._last_tracker_warn_phase: Optional[str] = None

        self.recorder: Optional[AuditRecorder] = None
        if self.record_audit:
            run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
            out_root = Path(audit_dir) if audit_dir else Path.home() / ".ros" / "robot_sorting_audits"
            self.recorder = AuditRecorder(out_root, run_id, self.cfg)

        if not self.standalone_mode:
            self._init_ros_interfaces()

    def _init_ros_interfaces(self) -> None:
        self.pubs = {
            "j1": self.create_publisher(Float64, "/jork_arm/joint_1/cmd_pos", 10),
            "j2": self.create_publisher(Float64, "/jork_arm/joint_2/cmd_pos", 10),
            "j3": self.create_publisher(Float64, "/jork_arm/joint_3/cmd_pos", 10),
            "j4": self.create_publisher(Float64, "/jork_arm/joint_4/cmd_pos", 10),
            "fl": self.create_publisher(Float64, "/jork_arm/finger_left/cmd_pos", 10),
            "fr": self.create_publisher(Float64, "/jork_arm/finger_right/cmd_pos", 10),
        }

        self.puck_pubs: Dict[Tuple[int, str], Any] = {}
        for pid in range(1, 16):
            self.puck_pubs[(pid, "x")] = self.create_publisher(Float64, f"/conveyor/puck_{pid}/cmd_x", 10)
            self.puck_pubs[(pid, "y")] = self.create_publisher(Float64, f"/conveyor/puck_{pid}/cmd_y", 10)

        self.grasp_pubs: Dict[Tuple[int, str], Any] = {}
        for pid in range(1, 16):
            self.grasp_pubs[(pid, "attach")] = self.create_publisher(
                Empty, f"/jork_arm/grasp/part_{pid:02d}/attach", 10
            )
            self.grasp_pubs[(pid, "detach")] = self.create_publisher(
                Empty, f"/jork_arm/grasp/part_{pid:02d}/detach", 10
            )
            self.create_subscription(
                String,
                f"/jork_arm/grasp/part_{pid:02d}/state",
                self._make_weld_state_cb(pid),
                10,
            )

        self.marker_pub = self.create_publisher(MarkerArray, "/sorting_cell/markers", 10)
        self.annotated_pub = self.create_publisher(Image, "/vision/annotated_image", 5)

        # Latest-sample QoS prevents stale backlog on /camera/image_raw and /joint_states.
        self.create_subscription(JointState, "/joint_states", self._joint_state_cb, 5)
        self.create_subscription(Image, "/camera/image_raw", self._camera_cb, 1)

        # Managed ROS 2 timer (replaces unmanaged background thread with silent except: pass).
        self.belt_timer = self.create_timer(0.02, self._belt_loop)

    def now_sim_sec(self) -> float:
        if not self.standalone_mode:
            return float(self.get_clock().now().nanoseconds) * 1e-9
        return time.monotonic()

    def now_wall_sec(self) -> float:
        return time.monotonic() - self.run_wall_start

    def log_info(self, msg: str) -> None:
        if not self.standalone_mode:
            self.get_logger().info(msg)
        else:
            print(f"[INFO] {msg}")

    def log_warn(self, msg: str) -> None:
        if not self.standalone_mode:
            self.get_logger().warn(msg)
        else:
            print(f"[WARN] {msg}", file=sys.stderr)

    def log_error(self, msg: str) -> None:
        if not self.standalone_mode:
            self.get_logger().error(msg)
        else:
            print(f"[ERROR] {msg}", file=sys.stderr)

    def _sleep_sim(self, seconds: float) -> None:
        """Sleep advancing via ROS 2 executor spins, draining ready callbacks to stay current."""
        if seconds <= 0.0:
            return
        if self.standalone_mode:
            time.sleep(min(seconds, 0.002))
            return
        target = self.now_sim_sec() + seconds
        while rclpy.ok() and self.now_sim_sec() < target:
            # Wait for at least one callback, then drain any additional ready messages without blocking.
            rclpy.spin_once(self, timeout_sec=0.005)
            for _ in range(16):
                if not rclpy.ok() or self.now_sim_sec() >= target:
                    break
                rclpy.spin_once(self, timeout_sec=0.0)

    def _make_weld_state_cb(self, part_id: int):
        def _cb(msg: Any) -> None:
            state = str(msg.data).strip().lower()
            if state:
                self.part_weld_state[part_id] = state
                self.part_weld_state_seq[part_id] = self.part_weld_state_seq.get(part_id, 0) + 1
                self.part_weld_state_any_received = True
        return _cb

    def _weld_state_bridge_available(self, part_id: int) -> bool:
        if self.part_weld_state_any_received:
            return True
        if self.standalone_mode:
            return False
        topic = f"/jork_arm/grasp/part_{part_id:02d}/state"
        return self.count_publishers(topic) > 0

    def _joint_state_cb(self, msg: Any) -> None:
        idx_map = {
            "joint_1": 0,
            "joint_2": 1,
            "joint_3": 2,
            "joint_4": 3,
            "finger_left_joint": 4,
            "finger_right_joint": 5,
        }
        for i, name in enumerate(msg.name):
            idx = idx_map.get(name)
            if idx is None or i >= len(msg.position):
                continue
            self.q_meas[idx] = float(msg.position[i])
            if i < len(msg.velocity):
                self.dq_meas[idx] = float(msg.velocity[i])
        self.joint_state_received = True
        if self.recorder is not None:
            self.recorder.log_joint_state(self.now_wall_sec(), self.now_sim_sec(), self.q_meas)

    def _camera_cb(self, msg: Any) -> None:
        now_sim = self.now_sim_sec()
        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        frame_time = stamp if stamp > 0.0 else now_sim
        try:
            rgb = self.vision.decode_ros_image(
                bytes(msg.data),
                int(msg.width),
                int(msg.height),
                int(msg.step),
                str(msg.encoding),
                frame_time,
                now_sec=now_sim if stamp > 0.0 else None,
            )
        except CameraFrameValidationError as exc:
            msg_str = str(exc)
            if "Stale camera frame" in msg_str or "Future-stamped" in msg_str:
                self.log_warn(f"[camera_cb] Dropping frame: {msg_str}")
                self.latest_detection = None
            else:
                self._record_fault("camera_cb", exc)
            return

        self.latest_rgb = rgb
        self.latest_frame_time = frame_time
        det = self.vision.detect_closest(rgb, timestamp_sec=frame_time)
        self.latest_detection = det
        if det is not None:
            self.detection_history.append(det)
            if len(self.detection_history) > 30:
                self.detection_history = self.detection_history[-30:]
            if self.belt_enabled_for_run:
                self.tracker.update(det, initial_vy=self.conveyor.current_speed)

        self._publish_annotated_image(rgb, det, msg.header)
        self._publish_markers(det)

    def _publish_annotated_image(self, rgb: np.ndarray, det: Optional[VisionDetection], header: Any) -> None:
        if self.standalone_mode:
            return
        overlay = _draw_overlay_rgb(rgb, det)
        out = Image()
        out.header = header
        out.height = int(overlay.shape[0])
        out.width = int(overlay.shape[1])
        out.encoding = "rgb8"
        out.is_bigendian = 0
        out.step = int(overlay.shape[1] * 3)
        out.data = overlay.tobytes()
        self.annotated_pub.publish(out)

    def _publish_markers(self, det: Optional[VisionDetection]) -> None:
        if self.standalone_mode:
            return
        ma = MarkerArray()
        for idx, (color, xyz) in enumerate(self.buckets.items()):
            m = Marker()
            m.header.frame_id = "world"
            m.ns = "buckets"
            m.id = idx
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = xyz[0], xyz[1], 0.04
            m.scale.x, m.scale.y, m.scale.z = 0.14, 0.14, 0.08
            m.color.a = 0.35
            m.color.r = 1.0 if color == "RED" else 0.1
            m.color.g = 0.1
            m.color.b = 0.9 if color == "BLUE" else 0.1
            ma.markers.append(m)

        if det is not None:
            dm = Marker()
            dm.header.frame_id = "world"
            dm.ns = "detection"
            dm.id = 100
            dm.type = Marker.SPHERE
            dm.action = Marker.ADD
            dm.pose.position.x = det.world_xy[0]
            dm.pose.position.y = det.world_xy[1]
            dm.pose.position.z = det.world_z_top
            dm.scale.x = dm.scale.y = dm.scale.z = 0.025
            dm.color.a = 0.9
            dm.color.r = 1.0 if det.color in ("RED", "YELLOW", "ORANGE", "PURPLE") else 0.1
            dm.color.g = 1.0 if det.color in ("GREEN", "YELLOW", "CYAN") else 0.1
            dm.color.b = 1.0 if det.color in ("BLUE", "CYAN", "PURPLE") else 0.1
            ma.markers.append(dm)

        self.marker_pub.publish(ma)

    def _record_fault(self, subsystem: str, exc: Exception) -> None:
        entry = {
            "wall_time_s": self.now_wall_sec(),
            "sim_time_s": self.now_sim_sec(),
            "subsystem": subsystem,
            "error_type": type(exc).__name__,
            "error_message": str(exc),
            "traceback": traceback.format_exc(),
        }
        self.audit_fault_log.append(entry)
        self.log_error(f"[{subsystem}] {type(exc).__name__}: {exc}")
        if self.recorder is not None:
            self.recorder.log_phase(entry["wall_time_s"], entry["sim_time_s"], subsystem, "fault", self.active_part_id, entry)

    def _belt_loop(self) -> None:
        try:
            now = self.now_sim_sec()
            if not self.belt_enabled_for_run:
                self.last_belt_time_sec = None
                if not self.standalone_mode and now > 0.0 and self.joint_state_received:
                    for p in self.conveyor.parts:
                        mx, my = Float64(), Float64()
                        mx.data, my.data = 0.0, 0.0
                        self.puck_pubs[(p.puck_id, "x")].publish(mx)
                        self.puck_pubs[(p.puck_id, "y")].publish(my)
                return

            if self.last_belt_time_sec is None:
                dt = 0.0
            else:
                dt = now - self.last_belt_time_sec
            self.last_belt_time_sec = now
            self.conveyor.step(dt)
            if abs(self.conveyor.target_speed - self.conveyor.current_speed) > 1e-4:
                self.tracker.set_velocity_hint(0.0, self.conveyor.current_speed)

            if not self.standalone_mode:
                for p in self.conveyor.parts:
                    dx, dy = self.conveyor.part_joint_offsets(p)
                    mx, my = Float64(), Float64()
                    mx.data, my.data = float(dx), float(dy)
                    self.puck_pubs[(p.puck_id, "x")].publish(mx)
                    self.puck_pubs[(p.puck_id, "y")].publish(my)

            if self.recorder is not None:
                self.recorder.log_conveyor(self.now_wall_sec(), now, self.conveyor)
        except Exception as exc:
            self.conveyor.emergency_stop()
            self._record_fault("conveyor_belt_loop", exc)

    def publish_cmd(self, q6: Sequence[float]) -> None:
        cmd = np.asarray(q6, dtype=float)
        cmd[4] = self.kin.clamp_finger(cmd[4])
        cmd[5] = self.kin.clamp_finger(cmd[5])
        self.q_cmd = cmd.copy()
        if self.standalone_mode:
            # First-order damped response for offline self-tests.
            effective = cmd.copy()
            if getattr(self, "_sim_block_between_jaws", False):
                # 22 mm block halts symmetrical parallel fingers around -0.0028 m.
                effective[4] = max(effective[4], -0.0028)
                effective[5] = max(effective[5], -0.0028)
            alpha = 0.85
            prev = self.q_meas.copy()
            self.q_meas = prev + alpha * (effective - prev)
            self.dq_meas = (self.q_meas - prev) / 0.02
            self.joint_state_received = True
            return
        for key, val in zip(("j1", "j2", "j3", "j4", "fl", "fr"), cmd):
            msg = Float64()
            msg.data = float(val)
            self.pubs[key].publish(msg)

    def _set_belt_speed(self, speed_m_s: float, part_id: Optional[int] = None) -> None:
        self.conveyor.set_target_speed(speed_m_s)
        self.tracker.set_velocity_hint(0.0, self.conveyor.current_speed)
        if self.recorder is not None:
            self.recorder.log_phase(
                self.now_wall_sec(),
                self.now_sim_sec(),
                "conveyor",
                "speed_target_changed",
                part_id,
                {"target_m_s": speed_m_s},
            )

    def move_quintic(
        self,
        target6: Sequence[float],
        duration: float,
        phase_name: str,
        part_id: Optional[int] = None,
        rate_hz: float = 60.0,
    ) -> float:
        """Execute velocity-capped quintic trajectory seeded from measured joint state."""
        q_start = self.q_meas.copy() if self.joint_state_received else self.q_cmd.copy()
        q_end = np.asarray(target6, dtype=float).copy()
        T = self.planner.minimum_duration(q_start, q_end, duration)
        steps = max(6, int(math.ceil(T * rate_hz)))
        dt = T / float(steps)

        self.active_phase = phase_name
        self.active_part_id = part_id
        t0_wall = self.now_wall_sec()
        if self.recorder is not None:
            self.recorder.log_phase(
                t0_wall, self.now_sim_sec(), phase_name, "started", part_id, {"duration_s": T, "target": q_end.tolist()}
            )

        for k in range(1, steps + 1):
            q_ref, _v_ref, _a_ref = self.planner.sample(q_start, q_end, k * dt, T)
            self.publish_cmd(q_ref)
            if self.recorder is not None:
                self.recorder.log_motion(self.now_wall_sec(), self.now_sim_sec(), phase_name, q_ref, self.q_meas)
            self._sleep_sim(dt)

        elapsed = self.now_wall_sec() - t0_wall
        if self.recorder is not None:
            self.recorder.log_phase(
                self.now_wall_sec(), self.now_sim_sec(), phase_name, "completed", part_id, {"elapsed_wall_s": elapsed}
            )
        return float(np.max(np.abs(q_end[:4] - self.q_meas[:4])))

    def move_puck_tracked(
        self,
        part: ConveyorPartConfig,
        z_start: float,
        z_end: float,
        finger_start: float,
        finger_end: float,
        duration: float,
        phase_name: str,
        roll_rad: float = 0.0,
        rate_hz: float = 60.0,
        target_color: Optional[str] = None,
    ) -> None:
        """Continuously update IK target from fresh vision (bounded) or conveyor model."""
        q_start = self.q_meas.copy() if self.joint_state_received else self.q_cmd.copy()
        eff_duration = float(duration)
        if phase_name == "approach_pre_descent":
            mx0, my0 = self.conveyor.part_world_xy(part)
            ik0 = self.kin.solve_ik(mx0, my0, z_start, roll=roll_rad)
            eff_duration = self.planner.minimum_duration(
                q_start, np.array([*ik0.q, finger_start, finger_start], dtype=float), duration
            )

        steps = max(6, int(math.ceil(eff_duration * rate_hz)))
        dt = eff_duration / float(steps)
        color_match = (target_color or part.color).upper()
        self.active_phase = phase_name
        self.active_part_id = part.part_id
        if self.recorder is not None:
            self.recorder.log_phase(
                self.now_wall_sec(),
                self.now_sim_sec(),
                phase_name,
                "started",
                part.part_id,
                {"duration_s": eff_duration, "z_start_m": z_start, "z_end_m": z_end},
            )

        for k in range(1, steps + 1):
            s, _ds, _dds = self.planner.quintic_scalars(k / float(steps))
            z_now = z_start + s * (z_end - z_start)
            f_now = finger_start + s * (finger_end - finger_start)
            model_xy = self.conveyor.part_world_xy(part)
            px, py = model_xy
            now_sim = self.now_sim_sec()
            age = self.tracker.measurement_age(now_sim)
            if (
                self.tracker.last_color == color_match
                and self.tracker.updates >= 2
                and 0.0 <= age <= 0.25
            ):
                vis_xy = self.tracker.extrapolate_from_measurement(
                    now_sim, 0.0, self.conveyor.current_speed
                )
                if vis_xy is not None:
                    dev = math.hypot(vis_xy[0] - model_xy[0], vis_xy[1] - model_xy[1])
                    if dev <= 0.015:
                        px, py = vis_xy
                    else:
                        warn_key = f"{part.part_id}:{phase_name}"
                        if self._last_tracker_warn_phase != warn_key:
                            self._last_tracker_warn_phase = warn_key
                            self.log_warn(
                                f"part_{part.part_id:02d} [{phase_name}]: vision/model deviation "
                                f"{dev * 1000:.1f} mm > 15.0 mm; using conveyor model."
                            )

            ik = self.kin.solve_ik(px, py, z_now, roll=roll_rad)
            # Smooth quintic blend from q_start on approach to eliminate step jumps.
            arm_q = (1.0 - s) * q_start[:4] + s * ik.q if phase_name == "approach_pre_descent" else ik.q
            q_ref = np.array([*arm_q, f_now, f_now], dtype=float)
            self.publish_cmd(q_ref)
            if self.recorder is not None:
                self.recorder.log_motion(self.now_wall_sec(), self.now_sim_sec(), phase_name, q_ref, self.q_meas)
            self._sleep_sim(dt)

        if self.recorder is not None:
            self.recorder.log_phase(self.now_wall_sec(), self.now_sim_sec(), phase_name, "completed", part.part_id)

    def _send_grasp_signal(self, part_id: int, action: str) -> bool:
        """Publish attach/detach via bridged ROS 2 topic (or optional gz CLI fallback)."""
        if self.dry_run or self.standalone_mode:
            return True
        if self.use_gz_cli:
            topic = f"/jork_arm/grasp/part_{part_id:02d}/{action}"
            proc = subprocess.run(
                ["gz", "topic", "-t", topic, "-m", "gz.msgs.Empty", "-p", " "],
                capture_output=True,
                text=True,
                timeout=3.0,
                check=False,
            )
            return proc.returncode == 0
        pub = self.grasp_pubs.get((part_id, action))
        if pub is None:
            return False
        pub.publish(Empty())
        return True

    def wait_for_sim_ready(self, timeout_wall_s: float = 30.0) -> bool:
        """Block until /clock > 0, /joint_states arrives, and Gazebo bridges are matched."""
        if self.standalone_mode:
            return True
        t0 = time.monotonic()
        deadline = t0 + timeout_wall_s
        while rclpy.ok() and time.monotonic() < deadline and self.now_sim_sec() <= 0.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.now_sim_sec() <= 0.0:
            self.log_error(f"Timed out after {timeout_wall_s:.1f}s waiting for /clock > 0.")
            return False

        while rclpy.ok() and time.monotonic() < deadline and not self.joint_state_received:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not self.joint_state_received:
            self.log_error(f"Timed out after {timeout_wall_s:.1f}s waiting for /joint_states.")
            return False

        required_pubs = list(self.pubs.values()) + list(self.puck_pubs.values())
        if not self.use_gz_cli and not self.dry_run:
            required_pubs.extend(self.grasp_pubs[(pid, "detach")] for pid in range(1, 16))
        pub_deadline = min(deadline, time.monotonic() + 10.0)
        unmatched = sum(1 for pub in required_pubs if pub.get_subscription_count() == 0)
        while rclpy.ok() and time.monotonic() < pub_deadline and unmatched > 0:
            rclpy.spin_once(self, timeout_sec=0.05)
            unmatched = sum(1 for pub in required_pubs if pub.get_subscription_count() == 0)
        if unmatched > 0:
            self.log_warn(
                f"Publisher discovery timed out with {unmatched}/{len(required_pubs)} unmatched topics."
            )
        self.log_info(
            f"Simulation ready in {time.monotonic() - t0:.2f}s wall (sim={self.now_sim_sec():.3f}s, "
            f"matched={len(required_pubs) - unmatched}/{len(required_pubs)} topics)."
        )
        return True

    def ensure_all_parts_detached(
        self, timeout_sim_s: float = 4.0, retry_interval_s: float = 0.15, min_sim_s: float = 0.60
    ) -> bool:
        """Ensure all 15 DetachableJoint plugins are detached before arm motion or belt start."""
        if self.standalone_mode or self.dry_run:
            self.startup_detach_done = True
            return True

        start_sim = self.now_sim_sec()
        deadline = start_sim + timeout_sim_s
        next_burst = start_sim
        bursts = 0

        while rclpy.ok():
            now = self.now_sim_sec()
            attached_ids = [pid for pid in range(1, 16) if self.part_weld_state.get(pid) == "attached"]
            confirmed_ids = [pid for pid in range(1, 16) if self.part_weld_state.get(pid) == "detached"]
            if len(confirmed_ids) == 15:
                self.startup_detach_done = True
                self.log_info(
                    f"Startup detach confirmed for all 15 parts in {now - start_sim:.2f}s sim ({bursts} bursts)."
                )
                return True
            if bursts >= 4 and (now - start_sim) >= min_sim_s and not attached_ids:
                self.startup_detach_done = True
                self.log_info(
                    f"Startup detach completed after {bursts} bursts ({now - start_sim:.2f}s sim): "
                    f"{len(confirmed_ids)}/15 explicitly confirmed 'detached', 0 reported 'attached'."
                )
                return True
            if now >= deadline:
                if attached_ids:
                    self.log_error(
                        f"Startup detach FAILED; parts still reported 'attached': {attached_ids}"
                    )
                    return False
                self.startup_detach_done = True
                self.log_warn(
                    f"Startup detach timeout with {len(confirmed_ids)}/15 confirmed; 0 reported 'attached'."
                )
                return True

            if now >= next_burst:
                for pid in range(1, 16):
                    if self.part_weld_state.get(pid) != "detached":
                        self._send_grasp_signal(pid, "detach")
                bursts += 1
                next_burst = now + retry_interval_s
            self._sleep_sim(0.03)
        return False

    def _command_and_confirm_weld(
        self,
        part_id: int,
        action: str,
        timeout_s: float = 0.80,
        retry_interval_s: float = 0.15,
        min_settle_s: float = 0.12,
    ) -> bool:
        """Publish attach/detach and wait for Gazebo DetachableJoint state confirmation & settle."""
        if self.dry_run or self.standalone_mode:
            return True
        expected = "attached" if action == "attach" else "detached"
        prev_state = self.part_weld_state.get(part_id)
        prev_seq = self.part_weld_state_seq.get(part_id, 0)
        start_sim = self.now_sim_sec()
        deadline = start_sim + timeout_s
        next_send = start_sim + retry_interval_s

        pub_ok = self._send_grasp_signal(part_id, action)
        while rclpy.ok():
            now = self.now_sim_sec()
            elapsed = now - start_sim
            bridge_live = self._weld_state_bridge_available(part_id)
            cur_state = self.part_weld_state.get(part_id)
            cur_seq = self.part_weld_state_seq.get(part_id, 0)
            confirmed = (cur_state == expected) and (cur_seq > prev_seq or prev_state == expected)

            if confirmed and elapsed >= min_settle_s:
                return True
            if not bridge_live and elapsed >= max(min_settle_s, 0.15):
                if not self._warned_no_weld_state_topic:
                    self._warned_no_weld_state_topic = True
                    self.log_warn(
                        "No DetachableJoint state feedback topic active; proceeding after settle delay."
                    )
                return pub_ok
            if now >= deadline:
                if bridge_live:
                    self.log_warn(
                        f"part_{part_id:02d}: {action} not confirmed within {timeout_s:.2f}s sim "
                        f"(state={cur_state!r}, prev={prev_state!r})."
                    )
                    return False
                return pub_ok
            if not confirmed and now >= next_send:
                pub_ok = self._send_grasp_signal(part_id, action) or pub_ok
                next_send = now + retry_interval_s
            self._sleep_sim(0.02)
        return False

    def _wait_for_fingers_settled(self, timeout_s: float = 1.2, min_dwell_s: float = 0.08) -> None:
        if self.standalone_mode:
            self.dq_meas[4:6] = 0.0
            return
        deadline = self.now_sim_sec() + timeout_s
        settled_since: Optional[float] = None
        while rclpy.ok() and self.now_sim_sec() < deadline:
            now = self.now_sim_sec()
            if max(abs(self.dq_meas[4]), abs(self.dq_meas[5])) <= self.grasp_eval.settled_vel_mps:
                if settled_since is None:
                    settled_since = now
                elif (now - settled_since) >= min_dwell_s:
                    return
            else:
                settled_since = None
            self._sleep_sim(0.02)

    def _is_valid_pickup_detection(
        self, det: Optional[VisionDetection], now_sim: float, enter_sim: Optional[float] = None
    ) -> bool:
        if det is None:
            return False
        age = now_sim - det.timestamp_sec
        if age > self.vision.max_frame_age_sec or age < -0.05:
            return False
        if not self.standalone_mode:
            if enter_sim is not None and det.timestamp_sec < enter_sim - 0.15:
                return False
            if abs(det.world_xy[1]) > 0.060:
                return False
        return True

    def _classify_part(self, part: ConveyorPartConfig, wait_s: float = 0.45) -> Tuple[Optional[str], str, float, bool]:
        """Return `(detected_color, pose_state, roll_rad, used_fallback)`.

        When running live with ROS 2, wait up to `wait_s` sim seconds for a fresh frame
        captured while the workpiece is near the pickup center (`|y| <= 0.060 m`) so
        side-face perspective distortion and stale prior detections cannot misclassify it.
        """
        enter_sim = self.now_sim_sec()
        if not self.standalone_mode:
            deadline = enter_sim + wait_s
            while rclpy.ok():
                if self._is_valid_pickup_detection(self.latest_detection, self.now_sim_sec(), enter_sim):
                    break
                if self.now_sim_sec() >= deadline:
                    break
                self._sleep_sim(0.02)

        det = self.latest_detection
        if self._is_valid_pickup_detection(det, self.now_sim_sec(), enter_sim):
            if self.recorder is not None:
                self.recorder.log_phase(
                    self.now_wall_sec(),
                    self.now_sim_sec(),
                    "vision",
                    "classification",
                    part.part_id,
                    {
                        "camera_detection_available": True,
                        "detected_color": det.color,
                        "expected_color": part.color,
                        "pose_state": det.pose_state,
                        "image_angle_rad": det.angle_rad,
                        "camera_xy_m": list(det.world_xy),
                        "metadata_fallback_used": False,
                    },
                )
            return det.color, det.pose_state, det.angle_rad, False

        if self.allow_metadata_fallback:
            if self.recorder is not None:
                self.recorder.log_phase(
                    self.now_wall_sec(),
                    self.now_sim_sec(),
                    "vision",
                    "classification",
                    part.part_id,
                    {
                        "camera_detection_available": False,
                        "detected_color": part.color,
                        "expected_color": part.color,
                        "pose_state": "Upright",
                        "metadata_fallback_used": True,
                    },
                )
            return part.color, "Upright", 0.0, True

        return None, "Upright", 0.0, False

    def _reset_detection_cache(self) -> None:
        self.tracker.reset()
        self.latest_detection = None
        self._last_tracker_warn_phase = None

    def process_part(self, part: ConveyorPartConfig, drop_tol_rad: float = 0.06) -> Dict[str, Any]:
        """Execute full deterministic sorting cycle for one workpiece."""
        t_start = self.now_wall_sec()
        color = part.color
        pose_state = "Upright"
        try:
            detected_color, pose_state, roll_rad, used_fallback = self._classify_part(part)
            if detected_color is None:
                self.log_warn(f"part_{part.part_id:02d}: no fresh camera detection; skipping (metadata fallback disabled).")
                return {
                    "id": part.part_id,
                    "color": part.color,
                    "state": pose_state,
                    "action": "SKIP (No Camera)",
                    "outcome": "SKIPPED_NO_DETECTION",
                    "time_s": 0.0,
                }
            color = detected_color

            if color not in TARGET_COLORS:
                self.log_info(f"part_{part.part_id:02d}: distractor {color} ({pose_state}) -> skip.")
                return {
                    "id": part.part_id,
                    "color": color,
                    "state": pose_state,
                    "action": "SKIP (Random)",
                    "outcome": "CIRCULATED LOOP",
                    "time_s": 0.0,
                }

            self.fsm.start_cycle()
            t_start_sim = self.now_sim_sec()
            z_grasp = self.kin.z_grasp_fallen if pose_state == "Tilted/Fallen" else self.kin.z_grasp_upright
            open_pos = 0.018 if pose_state == "Tilted/Fallen" else 0.015
            if self.recorder is not None:
                mx, my = self.conveyor.part_world_xy(part)
                self.recorder.log_phase(
                    self.now_wall_sec(),
                    t_start_sim,
                    "part",
                    "target_interception_started",
                    part.part_id,
                    {
                        "color": color,
                        "pose_state": pose_state,
                        "z_grasp_m": z_grasp,
                        "model_pickup_xy_m": [mx, my],
                        "used_metadata_fallback": used_fallback,
                    },
                )
            self._set_belt_speed(GRASP_SPEED_MPS, part.part_id)

            self.move_puck_tracked(
                part, 0.185, 0.175, open_pos, open_pos, 0.45, "approach_pre_descent", roll_rad, target_color=color
            )
            self.move_puck_tracked(
                part, 0.175, z_grasp, open_pos, open_pos, 0.55, "approach_final_descent", roll_rad, target_color=color
            )

            # Close fingers FIRST and wait for velocity settling before evaluating grasp state.
            self.move_puck_tracked(
                part, z_grasp, z_grasp, open_pos, -0.012, 0.50, "gripper_close", roll_rad, target_color=color
            )
            self._wait_for_fingers_settled(timeout_s=1.2, min_dwell_s=0.08)
            grasp = self.grasp_eval.evaluate(
                self.q_meas[4],
                self.q_meas[5],
                self.dq_meas[4],
                self.dq_meas[5],
                transport_mode="contact_only" if self.dry_run else "detachable_joint",
            )
            if grasp.status == GraspStatus.STILL_MOVING:
                self.log_warn(f"part_{part.part_id:02d}: {grasp.reason}")
            if self.recorder is not None:
                self.recorder.log_phase(
                    self.now_wall_sec(),
                    self.now_sim_sec(),
                    "grasp",
                    "finger_position_check",
                    part.part_id,
                    {
                        "status": grasp.status.value,
                        "finger_left_m": grasp.finger_left_m,
                        "finger_right_m": grasp.finger_right_m,
                        "object_detected": grasp.object_detected,
                        "transport_mode": grasp.transport_mode,
                        "used_metadata_fallback": used_fallback,
                    },
                )

            next_stage = self.fsm.on_grasp_verified(grasp.status != GraspStatus.EMPTY_CLOSE)
            if next_stage == SortingStage.SKIP_RECOVERY:
                self.move_puck_tracked(
                    part, z_grasp, 0.185, open_pos, open_pos, 0.40, "skip_retract", 0.0, target_color=color
                )
                self._set_belt_speed(CRUISE_SPEED_MPS, part.part_id)
                return {
                    "id": part.part_id,
                    "color": color,
                    "state": pose_state,
                    "action": "SKIP (Empty Grasp)",
                    "outcome": "GRASP_EMPTY_RECOVERY",
                    "time_s": self.now_wall_sec() - t_start,
                }

            t_att_req_sim = self.now_sim_sec()
            if self.recorder is not None:
                self.recorder.log_phase(
                    self.now_wall_sec(), t_att_req_sim, "grasp", "attach_requested", part.part_id, {"model": part.name}
                )
            attached = self._command_and_confirm_weld(
                part.part_id, "attach", timeout_s=0.80, retry_interval_s=0.15, min_settle_s=0.12
            )
            t_att_done_sim = self.now_sim_sec()
            if self.recorder is not None:
                self.recorder.log_phase(
                    self.now_wall_sec(),
                    t_att_done_sim,
                    "grasp",
                    "attach_result",
                    part.part_id,
                    {
                        "confirmed_by_gazebo": bool(attached),
                        "latency_sim_s": float(t_att_done_sim - t_att_req_sim),
                    },
                )
            if not attached:
                self.log_error(f"part_{part.part_id:02d}: attach unconfirmed; aborting lift and recovering.")
                self.move_puck_tracked(
                    part, z_grasp, 0.185, open_pos, open_pos, 0.40, "attach_fail_retract", 0.0, target_color=color
                )
                self.move_quintic(READY_POSE, 0.65, "return_to_ready", part.part_id)
                self._set_belt_speed(CRUISE_SPEED_MPS, part.part_id)
                return {
                    "id": part.part_id,
                    "color": color,
                    "state": pose_state,
                    "action": "SKIP (Attach Failed)",
                    "outcome": "ATTACH_FAILED_RECOVERY",
                    "time_s": self.now_wall_sec() - t_start,
                    "sim_time_s": self.now_sim_sec() - t_start_sim,
                }

            self.move_puck_tracked(
                part, z_grasp, 0.205, -0.012, -0.012, 0.50, "lift_clear_of_cradle", roll_rad, target_color=color
            )
            self._set_belt_speed(TRANSPORT_SPEED_MPS, part.part_id)

            # Staggered 3-column x 2-layer drop slots inside the 124x124 mm bucket cavity
            # so 5 blocks never form a tall tower that collides during later swings.
            bx, by, bz = self.buckets[color]
            slot_idx = self.bucket_drop_counts.get(color, 0)
            slot_offsets_m = (-0.034, 0.0, 0.034, -0.034, 0.034)
            tan_offset = slot_offsets_m[slot_idx % len(slot_offsets_m)]
            base_yaw = math.atan2(by - self.kin.y0, bx - self.kin.x0)
            r_drop = self.kin.horizontal_radius_for_z(bz)
            dyaw = tan_offset / max(r_drop, 0.05)
            drop_yaw = base_yaw + dyaw
            dx_slot = self.kin.x0 + r_drop * math.cos(drop_yaw)
            dy_slot = self.kin.y0 + r_drop * math.sin(drop_yaw)
            ik_hover = self.kin.solve_ik(dx_slot, dy_slot, 0.220, roll=0.0)
            ik_drop = self.kin.solve_ik(dx_slot, dy_slot, bz, roll=0.0)
            self.move_quintic([*ik_hover.q, -0.012, -0.012], 1.6, "transport_to_bucket_hover", part.part_id)
            drop_err = self.move_quintic([*ik_drop.q, -0.012, -0.012], 0.8, "bucket_final_descent", part.part_id)

            stage = self.fsm.on_drop_arrival_check(drop_err <= drop_tol_rad, drop_err)
            while stage == SortingStage.DROP_CHECK:
                drop_err = self.move_quintic([*ik_drop.q, -0.012, -0.012], 0.5, "bucket_arrival_retry", part.part_id)
                stage = self.fsm.on_drop_arrival_check(drop_err <= drop_tol_rad, drop_err)

            if self.recorder is not None:
                self.recorder.log_phase(
                    self.now_wall_sec(),
                    self.now_sim_sec(),
                    "bucket",
                    "drop_pose_arrival_check",
                    part.part_id,
                    {
                        "arrived": stage != SortingStage.SAFE_ABORT,
                        "bucket": color,
                        "slot_idx": slot_idx,
                        "max_joint_error_rad": float(drop_err),
                    },
                )

            if stage == SortingStage.SAFE_ABORT:
                self.log_error(f"part_{part.part_id:02d}: SAFE_ABORT ({'; '.join(self.fsm.state.faults)})")
                self._set_belt_speed(CRUISE_SPEED_MPS, part.part_id)
                return {
                    "id": part.part_id,
                    "color": color,
                    "state": pose_state,
                    "action": f"ABORT -> {color}",
                    "outcome": "SAFE_ABORT_NOT_RELEASED",
                    "time_s": self.now_wall_sec() - t_start,
                    "sim_time_s": self.now_sim_sec() - t_start_sim,
                }

            self.move_quintic([*ik_drop.q, 0.016, 0.016], 0.35, "open_jaws_at_drop_pose", part.part_id)
            t_det_req_sim = self.now_sim_sec()
            if self.recorder is not None:
                self.recorder.log_phase(
                    self.now_wall_sec(), t_det_req_sim, "release", "detach_requested", part.part_id, {"model": part.name}
                )
            released = self._command_and_confirm_weld(
                part.part_id, "detach", timeout_s=0.45, retry_interval_s=0.15, min_settle_s=0.15
            )
            stage = self.fsm.on_release_result(released)
            while stage == SortingStage.RELEASE:
                released = self._command_and_confirm_weld(
                    part.part_id, "detach", timeout_s=0.45, retry_interval_s=0.15, min_settle_s=0.15
                )
                stage = self.fsm.on_release_result(released)
            t_det_done_sim = self.now_sim_sec()

            if self.recorder is not None:
                self.recorder.log_phase(
                    self.now_wall_sec(),
                    t_det_done_sim,
                    "release",
                    "detach_result",
                    part.part_id,
                    {
                        "arm_arrived": True,
                        "confirmed_by_gazebo": bool(released),
                        "slot_idx": slot_idx,
                        "latency_sim_s": float(t_det_done_sim - t_det_req_sim),
                    },
                )
            if released:
                self.bucket_drop_counts[color] = slot_idx + 1

            self.move_quintic([*ik_hover.q, 0.016, 0.016], 0.40, "retract_from_bucket", part.part_id)
            self.move_quintic(READY_POSE, 0.65, "return_to_ready", part.part_id)
            self.fsm.on_retract_done()
            self._set_belt_speed(CRUISE_SPEED_MPS, part.part_id)

            elapsed = self.now_wall_sec() - t_start
            elapsed_sim = self.now_sim_sec() - t_start_sim
            outcome = "RELEASE_CONFIRMED_AND_ARM_SETTLED" if released else "SAFE_ABORT_RELEASE_FAILED"
            if self.recorder is not None:
                self.recorder.log_phase(
                    self.now_wall_sec(),
                    self.now_sim_sec(),
                    "part",
                    "sequence_finished",
                    part.part_id,
                    {"arm_arrived": True, "release_confirmed": bool(released), "outcome": outcome},
                )
            return {
                "id": part.part_id,
                "color": color,
                "state": pose_state,
                "action": f"SORT -> {color}",
                "outcome": outcome,
                "time_s": elapsed,
                "sim_time_s": elapsed_sim,
                "slot_idx": slot_idx,
            }
        except IKReachabilityError as exc:
            self._record_fault("ik_solver", exc)
            self._set_belt_speed(CRUISE_SPEED_MPS, part.part_id)
            return {
                "id": part.part_id,
                "color": color,
                "state": pose_state,
                "action": "SKIP (IK Fault)",
                "outcome": "IK_UNREACHABLE",
                "time_s": self.now_wall_sec() - t_start,
            }
        finally:
            self._reset_detection_cache()

    def run_all_parts(self) -> List[Dict[str, Any]]:
        if not self.wait_for_sim_ready():
            if self.recorder is not None:
                self.recorder.finalize(
                    self.part_results, self.now_wall_sec(), 0.0, status="failed_sim_not_ready"
                )
            return []
        self.run_sim_start = self.now_sim_sec()
        if not self.ensure_all_parts_detached():
            if self.recorder is not None:
                self.recorder.finalize(
                    self.part_results, self.now_wall_sec(), 0.0, status="failed_startup_detach"
                )
            return []
        self.move_quintic(READY_POSE, 1.0, "startup_to_ready")
        self._reset_detection_cache()
        self.last_belt_time_sec = None
        self.belt_enabled_for_run = True
        self._set_belt_speed(CRUISE_SPEED_MPS)

        while self.pending_ids and (self.standalone_mode or rclpy.ok()):
            part = self.conveyor.find_part_in_window(self.pending_ids)
            if part is None:
                self._sleep_sim(0.03)
                continue
            self.pending_ids.remove(part.part_id)
            res = self.process_part(part)
            self.part_results.append(res)
            self.log_info(f"Completed part_{part.part_id:02d}: {res['action']} -> {res['outcome']}")

        self._set_belt_speed(END_SPEED_MPS)
        if self.recorder is not None:
            self.recorder.finalize(
                self.part_results,
                self.now_wall_sec(),
                self.now_sim_sec() - self.run_sim_start,
            )
        return self.part_results


def run_self_test() -> int:
    """Offline end-to-end verification exercising kinematics, conveyor, vision, grasp & FSM."""
    ctrl = VisionSortingCell(standalone_mode=True, dry_run=True, allow_metadata_fallback=False)
    # Verify exact FK/IK at upright grasp & both buckets
    for label, xyz in [
        ("upright_pick", (ctrl.cfg["belt_x"], 0.0, ctrl.cfg["Z_grasp_upright"])),
        ("bucket_red", tuple(ctrl.cfg["buckets"]["RED"])),
        ("bucket_blue", tuple(ctrl.cfg["buckets"]["BLUE"])),
    ]:
        ik = ctrl.kin.solve_ik(*xyz)
        assert ik.within_limits and abs(ik.z_error_m) < 1e-4, f"{label} IK invalid: {ik}"

    # Verify synthetic overhead camera rendering for a RED upright block at pickup center
    rgb = np.full((240, 320, 3), 50, dtype=np.uint8)
    u0, v0 = ctrl.vision.project_world_to_pixel(ctrl.cfg["belt_x"] - 0.011, -0.011, BLOCK_UPRIGHT_TOP_Z_M)
    u1, v1 = ctrl.vision.project_world_to_pixel(ctrl.cfg["belt_x"] + 0.011, +0.011, BLOCK_UPRIGHT_TOP_Z_M)
    rgb[int(round(min(v0, v1))) : int(round(max(v0, v1))) + 1, int(round(min(u0, u1))) : int(round(max(u0, u1))) + 1] = (245, 25, 25)
    det = ctrl.vision.detect_closest(rgb, timestamp_sec=ctrl.now_sim_sec())
    assert det is not None and det.color == "RED" and det.pose_state == "Upright", f"Unexpected det: {det}"
    err_xy = math.hypot(det.world_xy[0] - ctrl.cfg["belt_x"], det.world_xy[1])
    assert err_xy < 0.003, f"Camera centroid error too large: {err_xy:.5f} m"

    # Re-stamp after first OpenCV import/detection so wall-clock test latency doesn't trip 0.5s staleness.
    from dataclasses import replace

    # 1) Unobstructed close must be caught as empty grasp and trigger safe recovery.
    ctrl.latest_detection = replace(det, timestamp_sec=ctrl.now_sim_sec())
    ctrl.q_meas = READY_POSE.copy()
    ctrl.joint_state_received = True
    ctrl.dq_meas[4:6] = 0.0
    ctrl._sim_block_between_jaws = False
    red_part = ctrl.conveyor.parts[0]
    empty_res = ctrl.process_part(red_part)
    assert empty_res["outcome"] == "GRASP_EMPTY_RECOVERY", f"Expected empty grasp recovery: {empty_res}"

    # 2) Occupied close (22 mm block halting fingers at -2.8 mm) must complete sort cleanly.
    ctrl.latest_detection = replace(det, timestamp_sec=ctrl.now_sim_sec())
    ctrl.q_meas = READY_POSE.copy()
    ctrl.dq_meas[4:6] = 0.0
    ctrl._sim_block_between_jaws = True
    res = ctrl.process_part(red_part)
    assert res["outcome"] == "RELEASE_CONFIRMED_AND_ARM_SETTLED", f"Unexpected cycle result: {res}"

    print(
        f"Self-test OK: color={det.color}, pose={det.pose_state}, "
        f"area={det.pixel_area}px, xy_err={err_xy * 1000:.2f}mm, "
        f"empty_guard=OK, full_cycle={res['outcome']}"
    )
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="4-DOF Vision-Guided Sorting Cell Controller")
    parser.add_argument("--config", default=None, help="Path to kinematics_config.json")
    parser.add_argument("--self-test", action="store_true", help="Run offline self-test and exit")
    parser.add_argument("--dry-run", action="store_true", help="Skip attach/detach signals")
    parser.add_argument("--allow-metadata-fallback", action="store_true", help="Allow config metadata fallback")
    parser.add_argument("--use-gz-cli", action="store_true", help="Use gz topic CLI instead of bridged Empty topics")
    parser.add_argument("--record-audit", action="store_true", help="Write telemetry audit directory")
    parser.add_argument("--audit-dir", default=None, help="Base directory for telemetry audits")
    args, _unknown = parser.parse_known_args()

    if args.self_test or not ROS2_AVAILABLE:
        return run_self_test()

    rclpy.init()
    node = VisionSortingCell(
        config_path=args.config,
        allow_metadata_fallback=args.allow_metadata_fallback,
        dry_run=args.dry_run,
        use_gz_cli=args.use_gz_cli,
        record_audit=args.record_audit,
        audit_dir=args.audit_dir,
        standalone_mode=False,
    )
    try:
        node.run_all_parts()
    finally:
        if node.recorder is not None:
            node.recorder.close()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
