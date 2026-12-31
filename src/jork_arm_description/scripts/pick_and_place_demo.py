#!/usr/bin/env python3
"""Calibrated pick-and-place demonstration for the 4-DOF JORK robotic arm.

Uses `sorting_core.py` and `kinematics_config.json` (matching `jork_arm.urdf.xacro`
with 4 revolute arm joints + 2 prismatic parallel gripper fingers).
Seeds quintic trajectories from measured `/joint_states`, validates IK limits,
and uses the ROS 2 simulation clock when running inside Gazebo.
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path
from typing import Optional, Sequence

import numpy as np

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from sorting_core import (  # noqa: E402
    IKReachabilityError,
    JorkKinematics,
    QuinticPlanner,
    load_kinematics_config,
)

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64

    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False
    Node = object  # type: ignore[assignment,misc]


class QuinticIKPickAndPlace(Node if ROS2_AVAILABLE else object):  # type: ignore[misc]
    """Validated Analytical IK & Quintic Trajectory demo for the 4-DOF JORK Arm."""

    def __init__(self, config_path: Optional[str] = None, standalone: bool = False):
        self.standalone = standalone or (not ROS2_AVAILABLE)
        if not self.standalone:
            super().__init__(
                "quintic_ik_pick_and_place",
                parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
            )

        self.cfg = load_kinematics_config(config_path)
        self.kin = JorkKinematics(self.cfg)
        self.planner = QuinticPlanner()
        self.current = np.zeros(6, dtype=float)
        self.measured = np.zeros(6, dtype=float)
        self.have_joint_states = False

        if not self.standalone:
            self.pubs = {
                "j1": self.create_publisher(Float64, "/jork_arm/joint_1/cmd_pos", 10),
                "j2": self.create_publisher(Float64, "/jork_arm/joint_2/cmd_pos", 10),
                "j3": self.create_publisher(Float64, "/jork_arm/joint_3/cmd_pos", 10),
                "j4": self.create_publisher(Float64, "/jork_arm/joint_4/cmd_pos", 10),
                "fl": self.create_publisher(Float64, "/jork_arm/finger_left/cmd_pos", 10),
                "fr": self.create_publisher(Float64, "/jork_arm/finger_right/cmd_pos", 10),
            }
            self.create_subscription(JointState, "/joint_states", self._joint_cb, 10)

    def _log(self, msg: str) -> None:
        if not self.standalone:
            self.get_logger().info(msg)
        else:
            print(f"[INFO] {msg}")

    def _now_sec(self) -> float:
        if not self.standalone:
            return float(self.get_clock().now().nanoseconds) * 1e-9
        return time.monotonic()

    def _sleep(self, seconds: float) -> None:
        if self.standalone:
            return
        deadline = self._now_sec() + seconds
        while rclpy.ok() and self._now_sec() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)

    def wait_for_ready(self, timeout_wall_s: float = 20.0) -> bool:
        if self.standalone:
            return True
        deadline = time.monotonic() + timeout_wall_s
        while rclpy.ok() and time.monotonic() < deadline and self._now_sec() <= 0.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        if self._now_sec() <= 0.0:
            self._log("Timed out waiting for /clock > 0.")
            return False
        while rclpy.ok() and time.monotonic() < deadline and not self.have_joint_states:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not self.have_joint_states:
            self._log("Timed out waiting for /joint_states.")
            return False
        pub_deadline = min(deadline, time.monotonic() + 5.0)
        while rclpy.ok() and time.monotonic() < pub_deadline and any(
            pub.get_subscription_count() == 0 for pub in self.pubs.values()
        ):
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def _joint_cb(self, msg: JointState) -> None:
        idx_map = {
            "joint_1": 0,
            "joint_2": 1,
            "joint_3": 2,
            "joint_4": 3,
            "finger_left_joint": 4,
            "finger_right_joint": 5,
        }
        for name, pos in zip(msg.name, msg.position):
            idx = idx_map.get(name)
            if idx is not None:
                self.measured[idx] = float(pos)
        self.have_joint_states = True

    def move_quintic(self, target: Sequence[float], duration: float = 2.0, rate_hz: float = 60.0) -> float:
        start = self.measured.copy() if self.have_joint_states else self.current.copy()
        goal = np.asarray(target, dtype=float).copy()
        goal[4] = self.kin.clamp_finger(goal[4])
        goal[5] = self.kin.clamp_finger(goal[5])
        T = self.planner.minimum_duration(start, goal, duration)
        steps = max(10, int(math.ceil(T * rate_hz)))
        dt = T / float(steps)

        for i in range(1, steps + 1):
            cmd, _vel, _acc = self.planner.sample(start, goal, i * dt, T)
            if not self.standalone:
                for key, val in zip(("j1", "j2", "j3", "j4", "fl", "fr"), cmd):
                    msg = Float64()
                    msg.data = float(val)
                    self.pubs[key].publish(msg)
            else:
                self.measured = cmd.copy()
            self._sleep(dt)

        self.current = goal.copy()
        return float(np.max(np.abs(goal[:4] - self.measured[:4])))

    def execute_workcell_cycle(self, bucket: str = "RED") -> None:
        bx, by, bz = self.cfg["buckets"][bucket.upper()]
        pick_x = float(self.cfg["belt_x"])
        pick_y = float(self.cfg["belt_y"])
        z_pick = float(self.cfg["Z_grasp_upright"])

        try:
            wp_hover_pick = self.kin.solve_ik(pick_x, pick_y, 0.210, pitch=0.0, roll=0.0)
            wp_grasp_pick = self.kin.solve_ik(pick_x, pick_y, z_pick, pitch=0.0, roll=0.0)
            wp_lift_pick = self.kin.solve_ik(pick_x, pick_y, 0.230, pitch=0.0, roll=0.0)
            wp_hover_drop = self.kin.solve_ik(bx, by, 0.230, pitch=0.0, roll=0.0)
            wp_place_drop = self.kin.solve_ik(bx, by, bz, pitch=0.0, roll=0.0)
        except IKReachabilityError as exc:
            raise RuntimeError(f"Configured pick-and-place waypoint unreachable: {exc}") from exc

        self._log(
            f"[IK] Grasp q (rad) = {np.round(wp_grasp_pick.q, 3).tolist()}, "
            f"FK radial err = {wp_grasp_pick.radial_error_m * 1000:+.2f} mm"
        )
        self._log("Step 1/8: Pre-grasp hover + open parallel gripper")
        self.move_quintic([*wp_hover_pick.q, 0.015, 0.015], duration=1.8)
        self._log(f"Step 2/8: Descend to ({pick_x:.4f}, {pick_y:.4f}, {z_pick:.3f} m)")
        self.move_quintic([*wp_grasp_pick.q, 0.015, 0.015], duration=1.6)
        self._log("Step 3/8: Close parallel fingers")
        self.move_quintic([*wp_grasp_pick.q, -0.012, -0.012], duration=1.0)
        self._sleep(0.35)
        self._log("Step 4/8: Vertical lift")
        self.move_quintic([*wp_lift_pick.q, -0.012, -0.012], duration=1.4)
        self._log(f"Step 5/8: Slew to {bucket.upper()} bucket hover ({bx:.4f}, {by:.4f} m)")
        self.move_quintic([*wp_hover_drop.q, -0.012, -0.012], duration=2.2)
        self._log(f"Step 6/8: Lower into {bucket.upper()} bucket (z={bz:.3f} m)")
        err = self.move_quintic([*wp_place_drop.q, -0.012, -0.012], duration=1.2)
        self._log(f"Step 7/8: Release payload (drop joint error={err:.4f} rad)")
        self.move_quintic([*wp_place_drop.q, 0.016, 0.016], duration=0.8)
        self._log("Step 8/8: Retract & return home")
        self.move_quintic([*wp_hover_drop.q, 0.016, 0.016], duration=1.0)
        self.move_quintic([0.0, 0.0, 0.0, 0.0, 0.016, 0.016], duration=1.8)
        self._log("[SUCCESS] Calibrated 4-DOF pick-and-place cycle completed.")


def main() -> int:
    parser = argparse.ArgumentParser(description="Calibrated 4-DOF IK Pick-and-Place Demo")
    parser.add_argument("--config", default=None, help="Path to kinematics_config.json")
    parser.add_argument("--bucket", choices=("RED", "BLUE"), default="RED", help="Target bucket")
    parser.add_argument("--self-test", action="store_true", help="Run offline without ROS 2")
    args, _ = parser.parse_known_args()

    if args.self_test or not ROS2_AVAILABLE:
        demo = QuinticIKPickAndPlace(config_path=args.config, standalone=True)
        demo.execute_workcell_cycle(bucket=args.bucket)
        return 0

    rclpy.init()
    node = QuinticIKPickAndPlace(config_path=args.config, standalone=False)
    try:
        if not node.wait_for_ready():
            return 1
        node._sleep(0.5)
        node.execute_workcell_cycle(bucket=args.bucket)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
