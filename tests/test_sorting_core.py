"""Unit and offline integration tests for the 4-DOF sorting cell."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
SCRIPTS_DIR = ROOT / "src" / "jork_arm_description" / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from sorting_core import (  # noqa: E402
    BLOCK_FALLEN_TOP_Z_M,
    BLOCK_LENGTH_M,
    BLOCK_UPRIGHT_TOP_Z_M,
    BLOCK_WIDTH_M,
    AuditRecorder,
    CameraFrameValidationError,
    GraspEvaluator,
    GraspStatus,
    IKReachabilityError,
    JorkKinematics,
    QuinticPlanner,
    SafetySortingFSM,
    SortingStage,
    StadiumConveyor,
    VisionProcessor,
    WorkpieceKalmanTracker,
    load_kinematics_config,
)
import pick_and_place_demo  # noqa: E402
import vision_sorting_cell  # noqa: E402

SYNTHETIC_RGB = {
    "RED": (250, 20, 20),
    "BLUE": (15, 25, 250),
    "YELLOW": (250, 235, 15),
    "PURPLE": (200, 20, 240),
    "ORANGE": (250, 115, 10),
    "CYAN": (15, 235, 235),
    "GREEN": (20, 235, 35),
}


@pytest.fixture()
def cfg():
    return load_kinematics_config()


def _render_block_rgb(
    vision: VisionProcessor,
    world_x: float,
    world_y: float,
    length_x: float,
    length_y: float,
    z_top: float,
    color_rgb: tuple[int, int, int],
    yaw_rad: float = 0.0,
) -> np.ndarray:
    """Render an exact pinhole top-down view of a rectangular block on a grey deck."""
    img = np.full((vision.height, vision.width, 3), 52, dtype=np.uint8)
    uu, vv = np.meshgrid(np.arange(vision.width), np.arange(vision.height))
    d = vision.cam_z - z_top
    wx = vision.cam_x - ((vv - vision.cy) / vision.fy) * d
    wy = vision.cam_y - ((uu - vision.cx) / vision.fx) * d
    dx = wx - world_x
    dy = wy - world_y
    c, s = math.cos(-yaw_rad), math.sin(-yaw_rad)
    lx = c * dx - s * dy
    ly = s * dx + c * dy
    mask = (np.abs(lx) <= length_x * 0.5) & (np.abs(ly) <= length_y * 0.5)
    img[mask] = color_rgb
    return img


def test_conveyor_matches_config_and_is_continuous(cfg):
    conv = StadiumConveyor(cfg)
    assert math.isclose(conv.perimeter, cfg["P_loop"], abs_tol=1e-4)
    for p in conv.parts:
        xr, yr = conv.stadium_rel_xy(p.s0)
        assert math.hypot(xr - p.xr0, yr - p.yr0) < 2e-4, f"Mismatch for {p.name}"
        ox, oy = conv.part_joint_offsets(p)
        assert math.hypot(ox, oy) < 2e-4

    # Check continuity across all 4 arc-length seams and wrap-around
    eps = 1e-5
    for seam in (0.0, conv.l_straight, conv.l_straight + conv.l_arc, 2 * conv.l_straight + conv.l_arc):
        p0 = conv.stadium_rel_xy(seam - eps)
        p1 = conv.stadium_rel_xy(seam + eps)
        assert math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 1e-3

    # Speed slew limiting & emergency stop
    conv.set_target_speed(0.042)
    conv.step(0.1)
    assert math.isclose(conv.current_speed, 0.008, abs_tol=1e-6)
    conv.emergency_stop()
    s_before = conv.loop_s
    conv.step(0.1)
    assert conv.loop_s == s_before and conv.current_speed == 0.0

    with pytest.raises(RuntimeError):
        conv.enabled = True
        conv.step(-0.01)


def test_kinematics_fk_ik_and_reachability(cfg):
    kin = JorkKinematics(cfg)
    ik_up = kin.solve_ik(cfg["belt_x"], cfg["belt_y"], cfg["Z_grasp_upright"])
    assert ik_up.within_limits and ik_up.reachable
    assert abs(ik_up.radial_error_m) < 5e-4
    assert abs(ik_up.z_error_m) < 1e-5

    # Honest reporting of 4-DOF radial coupling at fallen height & bucket drop
    ik_fallen = kin.solve_ik(cfg["belt_x"], cfg["belt_y"], cfg["Z_grasp_fallen"])
    assert math.isclose(ik_fallen.radial_error_m, -0.0176, abs_tol=2e-3)
    with pytest.raises(IKReachabilityError):
        kin.solve_ik(cfg["belt_x"], cfg["belt_y"], cfg["Z_grasp_fallen"], strict_radial=True, max_radial_error_m=0.005)

    ik_bucket = kin.solve_ik(*cfg["buckets"]["RED"])
    assert abs(ik_bucket.radial_error_m) < 0.050  # fits inside +/-62 mm inner bucket cavity

    # Reject unreachable Z and singularity (never silently clip to +/-0.85)
    with pytest.raises(IKReachabilityError):
        kin.solve_ik(cfg["belt_x"], cfg["belt_y"], 1.50)
    with pytest.raises(IKReachabilityError):
        kin.solve_ik(cfg["x0"], cfg["y0"], cfg["Z_grasp_upright"])


def test_quintic_boundary_conditions_and_velocity_scaling():
    planner = QuinticPlanner()
    s0, v0, a0 = planner.quintic_scalars(0.0)
    s1, v1, a1 = planner.quintic_scalars(1.0)
    assert s0 == 0.0 and v0 == 0.0 and a0 == 0.0
    assert s1 == 1.0 and v1 == 0.0 and a1 == 0.0

    q_start = np.array([0.0, 0.0, 0.0, 0.0, 0.015, 0.015])
    q_target = np.array([2.5, 0.5, -0.5, 0.0, -0.012, -0.012])
    T = planner.minimum_duration(q_start, q_target, requested_duration=0.4)
    assert T > 2.5  # scaled up so peak speed stays <= 1.8 rad/s on joint_1
    _, v_mid, _ = planner.sample(q_start, q_target, T * 0.5, T)
    assert abs(v_mid[0]) <= 1.8001


@pytest.mark.parametrize("color", list(SYNTHETIC_RGB.keys()))
def test_vision_all_7_colors_upright(cfg, color):
    vp = VisionProcessor(cfg)
    rgb = _render_block_rgb(
        vp, cfg["belt_x"] + 0.008, -0.025, BLOCK_WIDTH_M, BLOCK_WIDTH_M, BLOCK_UPRIGHT_TOP_Z_M, SYNTHETIC_RGB[color]
    )
    det = vp.detect_closest(rgb, timestamp_sec=1.0)
    assert det is not None, f"Missed {color}"
    assert det.color == color
    assert det.pose_state == "Upright", f"False fallen for upright {color}: area={det.pixel_area}, aspect={det.aspect_ratio:.2f}"
    err = math.hypot(det.world_xy[0] - (cfg["belt_x"] + 0.008), det.world_xy[1] - (-0.025))
    assert err < 0.003, f"XY parallax error too high for {color}: {err:.5f} m"


def test_vision_fallen_rotated_pose_and_angle(cfg):
    vp = VisionProcessor(cfg)
    yaw_gt = math.radians(30.0)
    rgb = _render_block_rgb(
        vp, cfg["belt_x"] - 0.005, 0.015, BLOCK_LENGTH_M, BLOCK_WIDTH_M, BLOCK_FALLEN_TOP_Z_M, SYNTHETIC_RGB["BLUE"], yaw_rad=yaw_gt
    )
    det = vp.detect_closest(rgb, timestamp_sec=2.0)
    assert det is not None
    assert det.color == "BLUE"
    assert det.pose_state == "Tilted/Fallen"
    assert abs(det.angle_rad - yaw_gt) < math.radians(5.0)
    err = math.hypot(det.world_xy[0] - (cfg["belt_x"] - 0.005), det.world_xy[1] - 0.015)
    assert err < 0.003


def test_vision_frame_validation_and_kalman_tracker(cfg):
    vp = VisionProcessor(cfg, max_frame_age_sec=0.5)
    with pytest.raises(CameraFrameValidationError):
        vp.decode_ros_image(b"\x00" * 10, 320, 240, 960, "rgb8", 1.0)
    with pytest.raises(CameraFrameValidationError):
        vp.decode_ros_image(b"\x00" * (320 * 240 * 3), 320, 240, 960, "mono8", 1.0)
    with pytest.raises(CameraFrameValidationError):
        vp.decode_ros_image(b"\x00" * (320 * 240 * 3), 320, 240, 960, "rgb8", timestamp_sec=1.0, now_sec=2.0)

    # bgr8 decoding properly swaps channels back to rgb8
    bgr = np.zeros((240, 320, 3), dtype=np.uint8)
    bgr[110:130, 150:170] = (250, 20, 20)  # pure blue in BGR
    decoded = vp.decode_ros_image(bgr.tobytes(), 320, 240, 960, "bgr8", timestamp_sec=2.0, now_sec=2.1)
    det = vp.detect_closest(decoded, timestamp_sec=2.0)
    assert det is not None and det.color == "BLUE"

    # Kalman tracker bridges dropped frames
    tracker = WorkpieceKalmanTracker()
    tracker.update(det, initial_vy=0.042)
    px, py = tracker.predict(2.5)
    assert py > det.world_xy[1] + 0.015 and abs(px - det.world_xy[0]) < 0.005


def test_grasp_evaluator_and_safety_fsm():
    ev = GraspEvaluator()
    assert ev.evaluate(-0.0028, -0.0028, 0.02, 0.02).status == GraspStatus.STILL_MOVING
    assert ev.evaluate(-0.010, -0.009, 0.001, 0.001).status == GraspStatus.EMPTY_CLOSE
    ok = ev.evaluate(-0.0028, -0.0027, 0.001, 0.001)
    assert ok.status == GraspStatus.OBJECT_PRESENT and ok.object_detected

    fsm = SafetySortingFSM(max_arrival_retries=2, max_release_retries=1)
    assert fsm.start_cycle() == SortingStage.APPROACH
    assert fsm.on_grasp_verified(False) == SortingStage.SKIP_RECOVERY

    fsm.start_cycle()
    assert fsm.on_grasp_verified(True) == SortingStage.LIFT
    assert fsm.on_drop_arrival_check(False, 0.12) == SortingStage.DROP_CHECK
    assert fsm.on_drop_arrival_check(False, 0.11) == SortingStage.DROP_CHECK
    assert fsm.on_drop_arrival_check(False, 0.10) == SortingStage.SAFE_ABORT

    fsm.start_cycle()
    assert fsm.on_drop_arrival_check(True, 0.02) == SortingStage.RELEASE
    assert fsm.on_release_result(False) == SortingStage.RELEASE
    assert fsm.on_release_result(False) == SortingStage.SAFE_ABORT


def test_offline_self_tests_and_audit_recorder(cfg, tmp_path):
    assert vision_sorting_cell.run_self_test() == 0
    demo = pick_and_place_demo.QuinticIKPickAndPlace(standalone=True)
    demo.execute_workcell_cycle(bucket="BLUE")

    rec = AuditRecorder(tmp_path, "test_run", cfg)
    conv = StadiumConveyor(cfg)
    rec.log_phase(0.1, 1.0, "part", "target_interception_started", 1, {"color": "RED"})
    rec.log_motion(0.2, 1.1, "approach", [0.0] * 6, [0.01] * 6)
    rec.log_joint_state(0.2, 1.1, [0.01] * 6)
    rec.log_conveyor(0.2, 1.1, conv)
    summary_path = rec.finalize([], wall_elapsed_s=0.5, sim_elapsed_s=0.5)
    assert summary_path.is_file()
    assert (tmp_path / "test_run" / "phase_events.csv").is_file()
    assert (tmp_path / "test_run" / "motion_tracking.csv.gz").is_file()
