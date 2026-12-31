# Vision-Guided 4-DOF Robotic Sorting Cell with Moving-Conveyor Interception

[![Repository consistency](https://github.com/Samarth-Amin/4-dof-robotic-arm-ros2-gazebo-color-sorting/actions/workflows/repository-validation.yml/badge.svg)](https://github.com/Samarth-Amin/4-dof-robotic-arm-ros2-gazebo-color-sorting/actions/workflows/repository-validation.yml)

**ROS 2 Jazzy · Gazebo Harmonic · SolidWorks · URDF/Xacro · Python · HSV/RGB Colour Segmentation · Constrained-Pose Analytical IK · Quintic Trajectories**

**Author:** Samarth Amin (`23bme005@nirmauni.ac.in`)  
**Discipline:** B.Tech Mechanical Engineering (Minor in Software Engineering), Nirma University

A simulation-based robotic manufacturing workcell combining a custom SolidWorks-derived **4-DOF revolute manipulator**, a **2-axis parallel gripper**, a continuously circulating **15-carrier stadium conveyor**, camera-primary HSV/RGB workpiece classification, and **model-synchronised moving-object interception**.

---

## Highlights

* **Mechanical & Simulation Architecture:** SolidWorks-derived 4-DOF arm (`joint_1` waist yaw, `joint_2` shoulder pitch, `joint_3` wrist pitch, `joint_4` wrist roll) and two prismatic gripper fingers (`finger_left_joint`, `finger_right_joint`), integrated with a 15-carrier closed-loop stadium conveyor ($P_{\mathrm{loop}} = 2.8796\text{ m}$) in ROS 2 Jazzy and Gazebo Harmonic.
* **Moving-Conveyor Interception & Control:** Closed-form constrained-pose inverse kinematics ($q_3 = -q_2$) with explicit joint-limit/reachability checks, velocity-capped $60\text{ Hz}$ fifth-order quintic trajectories seeded from measured `/joint_states`, explicit-Euler-stable PD gains, and slewed belt-speed synchronisation ($42 \rightarrow 6 \rightarrow 16\text{ mm/s}$ with $0.08\text{ m/s}^2$ acceleration limiting).
* **v0.2.0 Fixes & Full 5-Run Live Gazebo Verification:** Replaced the broken generator-wrapped controller with modular `sorting_core.py` + `vision_sorting_cell.py`, resolved Gazebo Harmonic's spawn-attached `DetachableJoint` bug with `startup_detach` + bridged `state` confirmation topics, retuned unstable `joint_3`/`joint_4` PD gains, upgraded to camera-primary HSV/RGB + PCA pose classification with `depth=1` latest-frame QoS, added a staggered 3×2 bucket drop-slot planner (`[-34, 0, +34, -34, +34] mm` tangential offsets), and validated across **5 full 15-workpiece live Gazebo Harmonic runs** (`75/75` workpieces verified: `25/25 RED`, `25/25 BLUE`, `25/25` distractors upright).
* **Baseline vs. v0.2.0 Measured Gains (`data/audits/comparison_summary.json`):** Mean target cycle time improved from `11.54 ± 0.77 s` (`n=2` pre-fix) to **`9.25 ± 0.84 s`** (`n=5` v0.2.0, **`19.8%` faster**), attach/detach confirmation latency dropped **`-91.2%` / `-88.4%`** (`1.45 s → 0.13 s` and `1.40 s → 0.16 s`), camera coverage rose from **`53.3% → 100.0%`**, upright pose accuracy rose from **`0.0% → 100.0%`**, and `joint_1`–`joint_4` RMS tracking errors dropped **`85.2%–95.8%`**.

---

## Visual Demonstration

* **Simulation Video:** 


https://github.com/user-attachments/assets/5375b9ef-bf01-4026-981f-5741450c76a7





<img width="3900" height="1650" alt="image" src="https://github.com/user-attachments/assets/3d44a954-8a24-415f-aec4-c2c58519600b" />


---

## 1. Project Overview

This repository implements an end-to-end CAD-to-ROS 2 simulation and validation workflow for a belt-and-bevel-driven robotic manipulator operating over a closed-loop stadium conveyor:
1. **Continuous Conveyor Circulation:** 15 workpieces circulate around a $2.8796\text{ m}$ stadium loop in arrival order. Ten are target blocks (`5 RED`, `5 BLUE`) arranged in uneven clusters, and five are distractors (`YELLOW`, `PURPLE`, `ORANGE`, `CYAN`, `GREEN`).
2. **Camera-Primary Vision & Interception Tracking:** An overhead RGB camera classifies workpiece colour and pose state (`Upright` vs. `Tilted/Fallen`) using calibrated HSV+RGB segmentation, two-pass height parallax correction, and PCA metric extents, paired with a bounded 2D Kalman tracker and conveyor model fallback during arm occlusion.
3. **Safety FSM & Telemetry Auditing:** A deterministic sorting state machine waits for finger velocity settling before evaluating grasp state, confirms Gazebo `DetachableJoint` state transitions via `<output_topic>`, verifies drop-pose arrival before opening jaws/detaching, and logs full telemetry compatible with `tools/analyze_audit.py`.

---

## 2. Workcell Architecture & Calibrated Configuration

All geometric parameters are verified across `config/kinematics_config.json`, `urdf/jork_arm.urdf.xacro`, `worlds/sorting_cell.sdf`, and `launch/gazebo.launch.py` by `scripts/check_project_consistency.py`:

| Parameter | Configuration Key | Calibrated Value |
| :--- | :--- | :--- |
| **Turret Yaw Axis Origin $(x_0, y_0)$** | `x0`, `y0` | $(0.0258,\; 0.0000)\text{ m}$ |
| **Shoulder Pitch Offset $(j_{2x}, Z_{\mathrm{shoulder}})$** | `j2_x`, `Z_shoulder` | $(-0.0581,\; 0.2581)\text{ m}$ |
| **Upper Arm Beam Length ($L_2$)** | `L2` | $0.2250\text{ m}$ |
| **Gripper Pad Offset $(X_{\mathrm{pad}}, Z_{\mathrm{pad}})$** | `X_pad`, `Z_pad` | $(0.0795,\; -0.0120)\text{ m}$ |
| **Nominal Grasp Reach ($R_{\mathrm{grasp}}$)** | `R_grasp` | $0.1908\text{ m}$ |
| **Grasp Heights ($Z_{\mathrm{upright}}, Z_{\mathrm{fallen}}$)** | `Z_grasp_upright`, `Z_grasp_fallen` | $0.0980\text{ m},\; 0.0800\text{ m}$ |
| **Overhead Camera Pose $(X, Y, Z, \mathrm{FOV}_h)$** | `cam_x`, `cam_y`, `cam_z`, `fov_h` | $(0.2166,\; 0.0000,\; 0.7200)\text{ m},\; 0.70\text{ rad}$ |
| **Active Conveyor Lane Center $(X_{\mathrm{belt}}, Y_{\mathrm{belt}})$** | `belt_x`, `belt_y` | $(0.2166,\; 0.0000)\text{ m}$ |
| **Straight Lane Bounds ($Y_{\mathrm{rear}}, Y_{\mathrm{front}}$)** | `y_rear`, `y_front` | $[-0.5500,\; +0.4500]\text{ m}$ ($L_{\mathrm{straight}} = 1.00\text{ m}$) |
| **Turnaround Drum Radius & Loop Perimeter** | `R_loop`, `P_loop` | $R_{\mathrm{loop}} = 0.1400\text{ m},\; P_{\mathrm{loop}} = 2.8796\text{ m}$ |
| **Sorting Bucket Centers (`RED`, `BLUE`)** | `buckets` | $\mathrm{RED}: (-0.0235, +0.1843, 0.1750)\text{ m}$, $\mathrm{BLUE}: (-0.0235, -0.1843, 0.1750)\text{ m}$ |

![Calibrated Kinematic Workspace Envelope](media/workspace_envelope.png)

### Quick Start (ROS 2 Jazzy + Gazebo Harmonic)

```bash
# Build in your ROS 2 workspace (copy or symlink src/jork_arm_description into ~/jork_ws/src/)
source /opt/ros/jazzy/setup.bash
cd ~/jork_ws
colcon build --packages-select jork_arm_description
source install/setup.bash

# Launch Gazebo Harmonic + bridged topics + camera-primary sorter node
ros2 launch jork_arm_description gazebo.launch.py run_sorter:=true rviz:=false

# Optional launch flags:
#   headless:=true                  Run gz sim server without GUI
#   rviz:=true                      Launch RViz2 (requires ros-jazzy-rviz2)
#   allow_metadata_fallback:=true   Allow config colour fallback if camera misses a frame
```

On Windows **WSLg** (if `gz sim gui` renders blank/invisible or hangs):
```bash
QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 MESA_GL_VERSION_OVERRIDE=3.3 \
  ros2 launch jork_arm_description gazebo.launch.py run_sorter:=true rviz:=false
```

### Verification & Tooling Commands

```bash
python3 -W error::DeprecationWarning src/jork_arm_description/scripts/check_project_consistency.py
python3 -m pytest -v tests/test_sorting_core.py
python3 src/jork_arm_description/scripts/vision_sorting_cell.py --self-test
python3 src/jork_arm_description/scripts/pick_and_place_demo.py --self-test
python3 tools/analyze_audit.py       # Regenerate the 4 pre-fix baseline audit plots (no pandas required)
python3 tools/compare_runs.py        # Compare pre-fix baseline vs. v0.2.0 5-run benchmark & regenerate 3 comparison plots
python3 sync_docs_and_plots.py       # Regenerate workspace, quintic trajectory, and torque plots
```

---

## 3. Mechanical Design and Kinematics

### Manipulator DOF Accounting & Modified DH Table
The URDF (`urdf/jork_arm.urdf.xacro`) models **4 independent revolute manipulator joints** (`joint_1` through `joint_4`) and **2 prismatic gripper finger joints** (`finger_left_joint`, `finger_right_joint`):

| Joint $i$ | URDF Joint Name | Parent $\rightarrow$ Child Link | Axis | Origin $(X, Y, Z)$ (m) | $\theta_i$ (rad) | $d_i$ (m) | $a_i$ (m) | $\alpha_i$ (rad) | Limits |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **1** | `joint_1` | `base_link` $\rightarrow$ `link_upright` | $Z_0$ (`0 0 1`) | $(0.0258, 0.0, 0.0800)$ | $q_1$ | $0.0800$ | $-0.0581$ | $-\pi/2$ | $[-\pi, +\pi]\text{ rad}$ |
| **2** | `joint_2` | `link_upright` $\rightarrow$ `link_arm_beam` | $Y_1$ (`0 1 0`) | $(-0.0581, 0.0, 0.1781)$ | $q_2$ | $0.1781$ | $0.2250$ | $0.0000$ | $[-1.20, +1.20]\text{ rad}$ |
| **3** | `joint_3` | `link_arm_beam` $\rightarrow$ `link_wrist` | $Y_2$ (`0 1 0`) | $(0.2250, 0.0, 0.0000)$ | $q_3$ | $0.0000$ | $0.0795$ | $-\pi/2$ | $[-1.57, +1.57]\text{ rad}$ |
| **4** | `joint_4` | `link_wrist` $\rightarrow$ `gripper_base` | $X_3$ (`1 0 0`) | $(0.0000, 0.0, 0.0000)$ | $q_4$ | $0.0000$ | $0.0000$ | $0.0000$ | $[-\pi, +\pi]\text{ rad}$ |
| **Gripper L** | `finger_left_joint` | `gripper_base` $\rightarrow$ `gripper_finger_left` | $+Y_4$ (`0 1 0`) | $(0.0535, +0.016, -0.012)$ | $0.0$ | $q_{f,L}$ | $0.0260$ | $0.0000$ | $[-0.016, +0.018]\text{ m}$ |
| **Gripper R** | `finger_right_joint` | `gripper_base` $\rightarrow$ `gripper_finger_right` | $-Y_4$ (`0 -1 0`) | $(0.0535, -0.016, -0.012)$ | $0.0$ | $q_{f,R}$ | $0.0260$ | $0.0000$ | $[-0.016, +0.018]\text{ m}$ |

### Constrained-Pose Analytical Inverse Kinematics
Keeping the gripper horizontal ($q_3 = -q_2$), the closed-form constrained-pose inverse kinematics equations implemented in `JorkKinematics.solve_ik()` are:

$$q_1 = \operatorname{atan2}(Y - y_0,\; X - x_0), \qquad q_2 = \arcsin\!\left(\frac{Z_{\mathrm{shoulder}} + Z_{\mathrm{pad}} - Z_{\mathrm{TCP}}}{L_2}\right), \qquad q_3 = -q_2$$

Instead of silently clipping out-of-range values, `solve_ik()` raises `IKReachabilityError` when a target violates joint limits or workspace reach and reports the true FK radial coupling residual: `-17.6 mm` at `Z_grasp_fallen = 0.080 m` and `+44.1 mm` at bucket drop `Z = 0.175 m` (inside the `±62 mm` inner bucket cavity).

---

## 4. Trajectory Generation, PD Control Retune & Tracking Telemetry

Point-to-point moves are interpolated at $60\text{ Hz}$ using a fifth-order quintic polynomial $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$, with velocity-aware minimum duration scaling and measured `/joint_states` seeding to prevent step discontinuities.

![Analytical Quintic Trajectory Profiles](media/quintic_trajectories.png)

### Explicit-Euler-Stable Gazebo PD Retune (`v0.2.0`)
During live Gazebo Harmonic (`dt = 0.002 s`) testing, the baseline `joint_3` gain (`d_gain = 16`) exceeded the explicit-Euler stability bound (`d * dt / I_3 ≈ 3.05 > 2.0`), causing `±3.0 rad/s` limit-cycle chatter and `~0.14–0.16 rad` steady lag that dipped the fingertips into the puck rim. All arm controllers in `urdf/jork_arm.urdf.xacro` are now retuned with explicit effort bounds (`cmd_max`/`cmd_min`):

| Joint | Baseline (`p`, `d`) | Retuned (`p`, `d`, `cmd_max`) | Live Measured At-Grasp Pitch / Error |
| :--- | :--- | :--- | :--- |
| **`joint_1`** | `200`, `28.0` | `300`, `6.0`, `±90 N·m` | `0.0000 rad` steady error |
| **`joint_2`** | `240`, `32.0` | `1000`, `16.0`, `±90 N·m` | `+0.0026 rad` gravity droop |
| **`joint_3`** | `140`, `16.0` (unstable) | `220`, `1.6`, `±50 N·m` | `+0.0031 rad`, `pitch = +0.0058 rad` (was `+0.140 rad`), zero chatter |
| **`joint_4`** | `45`, `6.0` | `60`, `0.6`, `±25 N·m` | `0.0000 rad` steady error |
| **`finger_left/right`** | `240`, `12.0` | `240`, `12.0`, `±70 N` | Smoothly clears puck rim by `~4.6 mm` |

![Commanded vs. Measured Joint Tracking Telemetry (v0.2.0 Run 5, Retuned PD)](media/v020_joint_and_conveyor.png)

![Commanded vs. Measured Joint Tracking Telemetry (Pre-Fix 2-Run Baseline)](media/audit_joint_tracking.png)

### Measured Joint Tracking Error Summary (Pre-Fix 2-Run Baseline)

| Joint Name | Run 1 RMS Error | Run 1 Max Abs Error | Run 2 RMS Error | Run 2 Max Abs Error | Primary Source of Peak Lag |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **`joint_1` (Waist Yaw)** | $0.473\text{ rad}$ | $2.062\text{ rad}$ | $0.473\text{ rad}$ | $1.986\text{ rad}$ | Large-angle slews ($\pm 1.83\text{ rad}$) between conveyor and buckets |
| **`joint_2` (Shoulder Pitch)** | $0.210\text{ rad}$ | $0.574\text{ rad}$ | $0.222\text{ rad}$ | $0.635\text{ rad}$ | Step transition at start of tracked approach descent |
| **`joint_3` (Wrist Pitch)** | $0.220\text{ rad}$ | $0.583\text{ rad}$ | $0.233\text{ rad}$ | $0.617\text{ rad}$ | Coupled $q_3 = -q_2$ horizontal-leveling tracking |
| **`joint_4` (Wrist Roll)** | $0.026\text{ rad}$ | $0.163\text{ rad}$ | $0.013\text{ rad}$ | $0.102\text{ rad}$ | Minor dynamic coupling during rapid turret slews |
| **`finger_left_joint`** | $7.10\text{ mm}$ | $23.61\text{ mm}$ | $8.79\text{ mm}$ | $26.09\text{ mm}$ | Step command from $+18\text{ mm}$ open to $-12\text{ mm}$ closed |
| **`finger_right_joint`** | $6.70\text{ mm}$ | $24.96\text{ mm}$ | $8.20\text{ mm}$ | $26.94\text{ mm}$ | Step command from $+18\text{ mm}$ open to $-12\text{ mm}$ closed |

---

## 5. Mechanical Torque Sizing

Evaluated from the URDF link inertial parameters (`link_arm_beam` = $1.40\text{ kg}$, `link_wrist` = $0.40\text{ kg}$, `gripper_base` + fingers = $0.59\text{ kg}$, with $r_{\mathrm{grip}} = L_2 + 0.5 X_{\mathrm{pad}}$) and a $0.25\text{ kg}$ rated payload at peak angular acceleration $\alpha_{\max} = 4.0\text{ rad/s}^2$ and safety factor $FS = 2.0$:

$$\tau_{\mathrm{static}} = 4.7071\text{ N}\cdot\text{m}, \qquad J_{\mathrm{eff}} = 0.1265\text{ kg}\cdot\text{m}^2, \qquad \tau_{\mathrm{dyn}} = 0.5060\text{ N}\cdot\text{m}$$

$$\tau_{\mathrm{design}} = FS \left(\tau_{\mathrm{static}} + J_{\mathrm{eff}}\alpha_{\max}\right) = 10.43\text{ N}\cdot\text{m}$$

*(Within the $10.71\text{ N}\cdot\text{m}$ NEMA 23 `23HS22-2804S` + 10:1 reduction estimate; note URDF effort limit remains `90 N·m`, so actuator saturation is not modeled in Gazebo.)*

![Mechanical Joint Torque Sizing](media/torque_analysis.png)

---

## 6. Conveyor Kinematics and Speed Slew Synchronization

The 15 carrier pucks circulate around the $2.8796\text{ m}$ stadium loop under an acceleration-limited speed profile (`max_slew_rate = 0.08 m/s²`), transitioning smoothly between $42\text{ mm/s}$ (cruise), $6\text{ mm/s}$ (co-moving grasp window), $16\text{ mm/s}$ (bucket transport), and $55\text{ mm/s}$ (end-of-run circulation).

![Conveyor Speed Synchronization & Loop Progression (Pre-Fix 2-Run Baseline)](media/audit_conveyor_kinematics.png)

---

## 7. Vision Classification, `DetachableJoint` Startup Fix & Grasp Verification

![Finger Position Check & Vision Coverage (Pre-Fix 2-Run Baseline)](media/audit_vision_and_grasp.png)

### Key Fixes Applied in `v0.2.0`
1. **`DetachableJoint` Spawn-Attached Fix:** In Gazebo Harmonic 8.16.0, `DetachableJoint` plugins always start **attached** at spawn (no `start_detached` SDF tag exists), which welded all 15 blocks to `gripper_base` and pinned `puck_3` so `puck_4` ran into it. Added `<output_topic>/jork_arm/grasp/part_{01..15}/state</output_topic>`, bridged all 15 `String` state topics and all 30 `attach`/`detach` `Empty` topics in `gazebo.launch.py`, added an `OnProcessExit` `startup_detach` handler after `spawn` (also covering `run_sorter:=false`), and guarded `vision_sorting_cell.py` to confirm `15/15` detached before enabling the belt or leaving `q = 0`.
2. **Camera-Primary HSV/RGB Vision & Pose Classification:** Uses exact pinhole back-projection matching `sorting_cell.sdf` (`RPY=(0, +pi/2, 0)`), two-pass height parallax correction (`z_top = 0.122 m` upright / `0.088 m` fallen), metric PCA extent classification (fixing the `len(xs) > 150` bug that mislabeled upright `22×22 mm` blocks spanning `~260–324 px` as `Tilted/Fallen`), `cv2.connectedComponentsWithStats` (with pure-NumPy BFS fallback), `depth=1` latest-frame QoS, callback draining, fresh-frame wait near pickup, and `allow_metadata_fallback:=false` by default.
3. **Bounded Tracker & Honest Grasp Evaluation:** Syncs tracker velocity hints during belt speed ramps and falls back to `conveyor.part_world_xy()` when camera age `> 0.25 s` or deviation `> 15 mm`. Waits for finger velocity settling before evaluating grasp state (`STILL_MOVING` / `EMPTY_CLOSE` / `OBJECT_PRESENT`), never overwrites empty grasps with a weld flag, and refuses to open/detach unless drop-pose arrival passes within tolerance.

### Live Verification (`v0.2.0` — 5 Full 15-Workpiece Gazebo Harmonic Runs)
* **5-Run Live Headless Gazebo Harmonic 8.16.0 Suite (`data/audits/20261231_v020_run01..05/`):** Executed with isolated `ROS_DOMAIN_ID` (`11–15`) and `GZ_PARTITION` (`jork_bench_r1..r5`), staggered 3-column × 2-layer bucket drop slots (`slot_offsets_m = (-0.034, 0.0, +0.034, -0.034, +0.034) m` tangential inside the `124 × 124 mm` bucket cavity), and `allow_metadata_fallback=False`.
  * **5 / 5 runs exited `0`** with `GRASP_EMPTY_RECOVERY = 0`, `ATTACH_FAILED_RECOVERY = 0`, and `min_puck_dist = 0.1771 m` (zero carrier overlap across `100,199` sampled poses).
  * **75 / 75 workpieces verified against 3D Gazebo `/pose/info` ground truth:** `25/25 RED` in `bucket_red`, `25/25 BLUE` in `bucket_blue`, and `25/25` distractors upright on their carrier pucks (`0.0°` max tilt, `≤ 2.0 mm` max cross-track error).
  * **75 / 75 camera detections** (`100.0%` coverage, `0` fallbacks, `100.0%` colour precision, `100.0%` upright pose accuracy).
* **Automated Static & Unit Checks:** `check_project_consistency.py` → **`32 passed, 4 warnings, 0 failures`**; `pytest tests/test_sorting_core.py` → **`14/14 passed`**.

---

## 8. Pre-Fix Baseline (`n=2`) vs. v0.2.0 (`n=5`) Live Gazebo Benchmark

All raw audit directories (`20261101T095100Z`, `20261101T095721Z`, and `20261231_v020_run01`–`run05`) are preserved under `data/audits/` and aggregated by `tools/compare_runs.py` into `data/audits/comparison_summary.json`.

![Pre-Fix Baseline vs. v0.2.0 Live Gazebo Harmonic Comparison](media/baseline_vs_v020_comparison.png)

![v0.2.0 5-Run Consistency, 8-Stage Breakdown & 3D Bucket Landing Scatter](media/v020_5run_benchmark.png)

### Aggregate Comparison: Pre-Fix Baseline (`n=2`) vs. v0.2.0 (`n=5`)

| Benchmark Metric | Pre-Fix Baseline (`n=2`) | v0.2.0 (`n=5` Live Runs) | Delta |
| :--- | :--- | :--- | :--- |
| **3D GT `RED` Bucket Landings** | Not verified offline | **`25 / 25 (100%)`** | Verified via `/pose/info` |
| **3D GT `BLUE` Bucket Landings** | Not verified offline | **`25 / 25 (100%)`** | Verified via `/pose/info` |
| **3D GT Distractors Upright on Puck** | Not verified offline | **`25 / 25 (100%)`** (`0.0°` tilt, `≤ 2.0 mm` err) | Zero collisions (`0.1771 m` min puck dist) |
| **Camera Detection Coverage** | `53.3%` | **`100.0%`** (`75 / 75`, `0` fallback) | **`+46.7 pp`** |
| **Colour Precision (when detected)** | `100.0%` | **`100.0%`** | Maintained |
| **Upright Pose Classification Accuracy** | `0.0%` (`len(xs) > 150` bug) | **`100.0%`** (`75 / 75`) | **`+100.0 pp`** |
| **Mean Target Cycle Time ($\pm$ SD, sim s)** | `11.54 ± 0.77 s` | **`9.25 ± 0.84 s`** (95% CI `±0.23 s`) | **`-19.8%`** (`19.8%` faster) |
| **Attach Confirmation Latency (sim s)** | `1.451 s` (`gz topic` CLI) | **`0.128 s`** (bridged `Empty` + `state`) | **`-91.2%`** (`11.4×` faster) |
| **Detach Confirmation Latency (sim s)** | `1.401 s` (`gz topic` CLI) | **`0.162 s`** (bridged `Empty` + `state`) | **`-88.4%`** (`8.6×` faster) |
| **`joint_1` RMS Tracking Error** | `0.473 rad` | **`0.020 rad`** | **`-95.8%`** |
| **`joint_2` RMS Tracking Error** | `0.216 rad` | **`0.013 rad`** | **`-93.9%`** |
| **`joint_3` RMS Tracking Error** | `0.227 rad` | **`0.016 rad`** | **`-93.1%`** |
| **`joint_4` RMS Tracking Error** | `0.020 rad` | **`0.003 rad`** | **`-85.2%`** |
| **`finger_left` / `finger_right` RMS Error** | `7.94 / 7.44 mm` | **`4.89 / 4.36 mm`** | **`-38.5% / -41.4%`** |

### Per-Run v0.2.0 Live Gazebo Harmonic Summary (`data/audits/20261231_v020_run01..05/`)

| Run ID | `RED` / `BLUE` / `DIST` (GT) | Min Puck Dist | Max Cross-Track / Tilt | Sim (s) / Wall (s) | RTF | Mean Cycle (s) | Cam % | Attach / Detach (s) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **`20261231_v020_run01`** | `5/5` / `5/5` / `5/5` | `0.1771 m` | `1.8 mm` / `0.0°` | `134.63 / 715.83` | `0.188` | `9.29 s` | `100.0%` | `0.126 / 0.161` |
| **`20261231_v020_run02`** | `5/5` / `5/5` / `5/5` | `0.1771 m` | `1.3 mm` / `0.0°` | `133.87 / 708.92` | `0.189` | `9.21 s` | `100.0%` | `0.127 / 0.163` |
| **`20261231_v020_run03`** | `5/5` / `5/5` / `5/5` | `0.1771 m` | `1.4 mm` / `0.0°` | `133.81 / 702.43` | `0.191` | `9.18 s` | `100.0%` | `0.133 / 0.164` |
| **`20261231_v020_run04`** | `5/5` / `5/5` / `5/5` | `0.1771 m` | `2.0 mm` / `0.0°` | `135.02 / 708.62` | `0.191` | `9.34 s` | `100.0%` | `0.127 / 0.160` |
| **`20261231_v020_run05`** | `5/5` / `5/5` / `5/5` | `0.1771 m` | `1.5 mm` / `0.0°` | `134.20 / 510.27` | `0.263` | `9.25 s` | `100.0%` | `0.126 / 0.162` |

*(Runs 1–2 and 3–4 executed concurrently in 2-run waves; Run 5 ran solo, raising RTF from `~0.19` to `0.263`.)*

### Mean 8-Stage Manipulation Duration per Target Workpiece (Sim s)

| Stage # | Manipulation Phase | Pre-Fix Mean (`n=2`) | v0.2.0 Mean (`n=5`) | Delta |
| :--- | :--- | :--- | :--- | :--- |
| **1** | **Approach (`pre_descent` + `final_descent`)** | `1.12 s` | `1.45 s` | `+0.33 s` |
| **2** | **Attach Confirmation Wait (`attach_requested → result`)** | `1.45 s` | **`0.13 s`** | **`-1.32 s`** |
| **3** | **Finger Closure & Check (`gripper_close`)** | `0.79 s` | `0.84 s` | `+0.05 s` |
| **4** | **Lift Clear of Cradle (`lift_clear_of_cradle`)** | `0.55 s` | `0.54 s` | `-0.01 s` |
| **5** | **Transport to Bucket Hover (`transport_to_bucket_hover`)** | `2.07 s` | `2.09 s` | `+0.02 s` |
| **6** | **Bucket Final Descent & Arrival Settle** | `1.77 s` | **`0.87 s`** | **`-0.90 s`** |
| **7** | **Release & Detach Confirmation (`detach_requested → result`)** | `2.18 s` | **`0.81 s`** | **`-1.37 s`** |
| **8** | **Retract & Return to Side-Ready Posture** | `1.61 s` | `2.52 s` | `+0.91 s` |
| **Total** | **Complete Target Manipulation Cycle** | **`11.54 s`** | **`9.25 s`** | **`-2.28 s (-19.8%)`** |

![Measured 15-Block Cycle Time & Phase Breakdown (Pre-Fix Baseline)](media/audit_cycle_breakdown.png)

*(Note: Pre-fix Runs 1 and 2 (`20261101T095100Z`, `20261101T095721Z`) remain archived unchanged under `data/audits/` with their original `tools/analyze_audit.py` charts.)*

---

## 9. Known Simulation Scope & Limits

* Transport still uses Gazebo's `DetachableJoint` constraint during slews (not pure frictional Fin Ray contact), and finger friction is tuned to `mu = 250`.
* `joint_2` URDF effort limit is `90 N·m` (above the `10.71 N·m` reference actuator estimate), so actuator saturation is not modeled.
* Under the 4-DOF horizontal-tool constraint ($q_3 = -q_2$), radial reach shifts `-17.6 mm` at `Z_grasp_fallen = 0.080 m` and `+44.1 mm` at bucket drop `Z = 0.175 m` (inside the `±62 mm` inner bucket cavity).
* Release confirmation inside the ROS 2 controller checks Gazebo's `DetachableJoint` state topic rather than live 3D bucket occupancy sensing; the 3D bucket landings and upright distractor poses reported above for `v0.2.0` (`25/25 RED`, `25/25 BLUE`, `25/25` distractors) were verified offline against Gazebo `/pose/info` logs.

---

## 10. Repository Structure

```text
4-dof-robotic-arm-ros2-gazebo-color-sorting/
├── .github/workflows/
│   └── repository-validation.yml        # CI: py_compile, consistency check, pytest, self-test
├── README.md
├── sync_docs_and_plots.py               # Generates workspace, trajectory & torque plots
├── data/
│   └── audits/
│       ├── comparison_summary.json      # Aggregated Pre-Fix vs. v0.2.0 5-run benchmark metrics
│       ├── 20261101T095100Z/            # Pre-fix Run 1 summary JSON, phase events & gzipped telemetry
│       ├── 20261101T095721Z/            # Pre-fix Run 2 summary JSON, phase events & gzipped telemetry
│       └── 20261231_v020_run01..05/     # 5 live Gazebo Harmonic v0.2.0 audits + ground_truth_validation.json
├── media/
│   ├── workspace_envelope.png
│   ├── quintic_trajectories.png
│   ├── torque_analysis.png
│   ├── baseline_vs_v020_comparison.png  # 4-panel Pre-Fix vs. v0.2.0 dashboard
│   ├── v020_5run_benchmark.png          # 5-run consistency, 8-stage breakdown & 3D bucket scatter
│   ├── v020_joint_and_conveyor.png      # v0.2.0 retuned PD joint tracking telemetry
│   ├── audit_cycle_breakdown.png
│   ├── audit_joint_tracking.png
│   ├── audit_vision_and_grasp.png
│   └── audit_conveyor_kinematics.png
├── tests/
│   └── test_sorting_core.py             # 14 unit & synthetic pinhole vision tests (pytest)
├── tools/
│   ├── analyze_audit.py                 # Dependency-light telemetry parser & baseline audit plot generator
│   └── compare_runs.py                  # Pre-Fix vs. v0.2.0 multi-run comparator & dashboard generator
└── src/
    └── jork_arm_description/
        ├── CMakeLists.txt
        ├── package.xml
        ├── config/kinematics_config.json
        ├── launch/
        │   ├── display.launch.py
        │   └── gazebo.launch.py
        ├── meshes/                      # 7 SolidWorks-exported STL subassemblies
        ├── rviz/view_arm.rviz
        ├── scripts/
        │   ├── sorting_core.py          # Pure-Python kinematics, conveyor, vision, tracker, grasp & FSM
        │   ├── vision_sorting_cell.py   # ROS 2 Jazzy sorting-cell controller node
        │   ├── pick_and_place_demo.py   # Calibrated 4-DOF IK pick-and-place demo node
        │   └── check_project_consistency.py
        ├── urdf/jork_arm.urdf.xacro
        └── worlds/
            ├── pick_and_place.sdf
            └── sorting_cell.sdf
```
