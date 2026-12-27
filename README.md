# RA4 — Robot Arm and Mobile Mapping (ROS 2 Lyrical + Gazebo Jetty)

**English** · [Türkçe](README.tr.md)

An end-to-end robotics project built with ROS 2 and Gazebo around two robots of my own design:
**RA4**, a 4-DoF articulated arm with a two-jaw gripper, and **RA4 Rover**, a differential-drive
mobile robot with a 2D lidar. Modelling, control, sensing, decision making and mapping live in
one repository. The math-heavy parts (kinematics, filtering, occupancy-grid mapping) are written
as ROS-independent Python cores and covered by unit tests; ROS nodes are thin wrappers around them.

![RA4 running a motion sequence in Gazebo](ra4_demo.gif)

The project was built in three stages:

| Stage | What it adds | Packages |
|---|---|---|
| **1 — Arm and simulation** | URDF/Xacro model, ros2_control joint control, forward kinematics with an error analysis against Gazebo, wrist IMU and camera, motion sequence, live sensor plots | `ra4_description`, `ra4_bringup`, `ra4_control` |
| **2 — Thermal sensing and reflex** | Virtual temperature sensor (distance-dependent, Gaussian noise), Kalman filter + hysteresis decision layer, 12-state machine, two-jaw gripper, five human-like reflex behaviours, live control panel | `ra4_thermal` |
| **3 — 2D occupancy-grid mapping** | RA4 Rover, an apartment world with rooms and corridors, a hand-written log-odds mapper (no SLAM package), comparison against ground truth, parameter study | `ra4_mapping` |

| | |
|---|---|
| **Arm kinematic class** | R ⊢ R ∥ R ∥ R (articulated arm + wrist), 4 revolute joints |
| **Sensors** | Wrist IMU (100 Hz) and camera (320×240, 10 Hz); virtual palm thermometer (20 Hz); 360° lidar on the rover (10 Hz) |
| **Stack** | ROS 2 Lyrical, Gazebo Jetty (gz-sim 10), ros2_control, ros_gz, Python 3 |
| **Tested on** | Ubuntu 26.04 arm64 (VMware Fusion on Apple M4), software rendering |

**Contents:** [Highlights](#highlights) · [Repository layout](#repository-layout) ·
[Install](#install) · [Stage 1 — Arm](#stage-1--arm-and-simulation) ·
[Stage 2 — Thermal reflex](#stage-2--thermal-sensing-and-reflex) ·
[Stage 3 — Mapping](#stage-3--2d-occupancy-grid-mapping) ·
[The math, step by step](#the-math-step-by-step) · [Where each calculation lives](#where-each-calculation-lives) ·
[Design decisions](#design-decisions) · [Troubleshooting](#troubleshooting)

## Highlights

- **Own mapping implementation.** Log-odds occupancy grid with Bresenham ray casting, per-scan
  de-duplication, clamping and pose interpolation. Against ground truth: occupied precision 1.000,
  F1 0.966, cell accuracy 0.977, 99 % of occupied cells within 5 cm of a real surface.
- **Noise-robust decisions.** A scalar Kalman filter, hysteresis and a confirmation counter turn a
  noisy virtual sensor into stable decisions; an ablation script measures each layer. The reflex
  levels use a narrower hysteresis on purpose (fail-safe: when unsure, pull back instead of grasping).
- **Reproducible experiments.** Seeded scenes, an experiment runner that isolates every run in its own
  process group, CSV logs, a bag-replay tool that re-maps the same drive with five parameter sets.
- **One source of truth for geometry.** `geometry.yaml` drives both the URDF and the Python
  kinematics; `apartment.layout.yaml` generates both the Gazebo world and the ground-truth map.
- **Tested cores.** 76 unit tests (kinematics, filters, classifier, gripper geometry, mapping,
  map I/O and evaluation).

## Repository layout

```
src/
├── ra4_description/   URDF/Xacro of the arm + gripper, geometry.yaml, RViz config
├── ra4_bringup/       Gazebo world, sim.launch.py, ros_gz bridge, ros2_control controllers
├── ra4_control/       kinematics library (FK, closed-form IK), FK error analysis, motion sequence, plots
├── ra4_thermal/       virtual sensor, decision node (state machine), object carrier, panel, experiments
└── ra4_mapping/       RA4 Rover, apartment world, occupancy mapper, map save/compare, bag replay
docs/media/            images used in this README
```

## Install

```bash
mkdir -p ~/ra4_ws && cd ~/ra4_ws
git clone https://github.com/Asli-nur-t/ra4-ros2-robot-arm .     # src/ must be in this folder
rosdep install --from-paths src --ignore-src -y
sudo apt install ros-lyrical-teleop-twist-keyboard ros-lyrical-nav2-map-server
colcon build --symlink-install
source install/setup.bash
colcon test && colcon test-result --verbose                       # unit tests
```

In a VM without a working GPU driver, run Gazebo with software rendering
(`export LIBGL_ALWAYS_SOFTWARE=1`).

## Stage 1 — Arm and simulation

### Links and joints

All dimensions come from one file, [`geometry.yaml`](src/ra4_description/config/geometry.yaml), used by
both the URDF and the Python kinematics, so the two cannot drift apart.

| Frame | Link | Joint | Axis | Offset in parent frame | Limit [rad] |
|---|---|---|---|---|---|
| 0 | `base_link` | `world_joint` (fixed) | — | (0, 0, 0) | — |
| 1 | `turret_link` | `joint1` base yaw | z | (0, 0, h0 = 0.08) | ±3.05 |
| 2 | `upper_arm_link` | `joint2` shoulder | y | (0, 0, h1 = 0.17) | ±1.70 |
| 3 | `forearm_link` | `joint3` elbow | y | (0, 0, l2 = 0.32) | ±2.30 |
| 4 | `wrist_link` | `joint4` wrist | y | (0, 0, l3 = 0.26) | ±2.00 |
| 5 | `tool0` | `tool_joint` (fixed) | — | (0, 0, l4 = 0.11) | — |

At q = 0 the arm points straight up and the end effector is at (0, 0, 0.94) m; reach radius 0.69 m.

### Forward kinematics

Each frame is translated along z and then rotated about its own joint axis:

```
0T1 = Trans(0,0,h0) · Rot_z(q1)      1T2 = Trans(0,0,h1) · Rot_y(q2)
2T3 = Trans(0,0,l2) · Rot_y(q3)      3T4 = Trans(0,0,l3) · Rot_y(q4)      4T5 = Trans(0,0,l4)
0T5 = 0T1 · 1T2 · 2T3 · 3T4 · 4T5
```

Closed form (φ2 = q2, φ3 = q2+q3, φ4 = q2+q3+q4):

```
r = l2·sin φ2 + l3·sin φ3 + l4·sin φ4
x = cos q1 · r,   y = sin q1 · r
z = h0 + h1 + l2·cos φ2 + l3·cos φ3 + l4·cos φ4
```

The matrix product was checked against an independent URDF library (yourdfpy) on 2000 random
configurations (largest difference 3·10⁻¹⁶). `ros2 run ra4_control fk_calc 0.5 0.4 0.6 0.3`
prints the intermediate matrices for any configuration.

### Running

```bash
ros2 launch ra4_description display.launch.py      # inspect the model in RViz with sliders
ros2 launch ra4_bringup sim.launch.py              # Gazebo + controllers + bridge (rviz:=true)

ros2 control list_controllers
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [joint1, joint2, joint3, joint4], points: [{positions: [0.5, 0.6, 0.8, 0.4], time_from_start: {sec: 3}}]}"
ros2 run ra4_control fk_eval                       # FK vs Gazebo error analysis -> ~/ra4_results/
ros2 run ra4_control visualizer                    # live joint / IMU / end-effector plots + camera
ros2 run ra4_control sequence                      # home -> A -> B -> C -> home
```

| Topic / action | Type | Description |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | Joint angles [rad] and velocities |
| `/ra4/ee_pose` | `geometry_msgs/PoseStamped` | End effector w.r.t. `base_link`, from the physics engine |
| `/ra4/imu`, `/ra4/camera/image` | `sensor_msgs/Imu`, `sensor_msgs/Image` | Wrist IMU and camera |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Joint goals |

## Stage 2 — Thermal sensing and reflex

A two-jaw **gripper** and a **temperature sensor** in the palm were added to the arm. Objects at
different temperatures stand in front of the robot; three drop-off plates (COLD blue, WARM green,
HOT orange) are behind it. The robot approaches each object, senses its temperature and reacts
according to how hot it *feels*.

![RA4 sorting objects by temperature in Gazebo (5× speed)](docs/media/thermal_demo.gif)

*A run in Gazebo at 5× speed: reflexes on very hot and very cold objects, the rest carried to their plates.*

Behaviour per level:

| Felt temperature | Level | Arm | Gripper |
|---|---|---|---|
| ≤ 5 °C | VERY COLD | Does not grasp; pulls back slowly, wrist shivers 3 times | Makes a fist and chatters, then opens |
| 5–18 °C | COLD | Grasps, carries **slowly** (×0.7) to the COLD plate | Deep, firm grip; closes in 1.2 s |
| 18–38 °C | WARM | Grasps, carries at normal speed to the WARM plate | Normal grip at 65 % of object height |
| 38–50 °C | HOT | Grasps only by the top rim, carries **fast** (×1.4) to the HOT plate | Fingertips only, instant close; shakes after release |
| ≥ 50 °C | VERY HOT | Does not grasp; jerks up and back as fast as the joints allow | Snaps wide open, then shakes twice |
| invalid | — | No valid reading at probing height: skips the object | Stays open |

![Gripper behaviour per level](docs/media/gripper_modes.png)

All objects look the same grey in Gazebo; the robot learns temperatures only through the sensor.

### Virtual sensor (`virtual_thermo_sensor`)

The sensor position comes from `/joint_states` and forward kinematics. The temperature of the
**nearest** object decays exponentially with the distance to its surface:

```
d       = shortest distance from the sensor to the object surface (cylinder)
T_true  = T_ambient + (T_object − T_ambient) · exp(−d / λ)      λ = 0.06 m
T_meas  = T_true + n,   n ~ N(0, σ²)                             σ = 1.0 °C
```

- **Detection range:** 0.12 m. With no object in range the reading is **invalid**: the sensor
  publishes `temperature = NaN`, `variance = 0` and `/ra4/ee_temperature/valid = false`.
- Output: `/ra4/ee_temperature` (`sensor_msgs/Temperature`, °C, 20 Hz, frame `thermo_sensor_link`).

### Decision node (`thermal_reflex`)

```mermaid
stateDiagram-v2
    [*] --> WAIT_SYSTEM
    WAIT_SYSTEM --> HOME: controllers ready
    HOME --> SELECT
    SELECT --> APPROACH: next object
    SELECT --> DONE: no objects left
    APPROACH --> PROBE: 16 cm above the object
    PROBE --> HOT_REFLEX: VERY HOT (confirmed, even while descending)
    PROBE --> COLD_REFLEX: VERY COLD (confirmed, even while descending)
    PROBE --> GRASP: COLD / WARM / HOT (20 samples at probing height)
    PROBE --> NO_READING: no valid reading for 3 s
    GRASP --> TRANSPORT
    TRANSPORT --> PLACE
    PLACE --> SELECT
    HOT_REFLEX --> SELECT
    COLD_REFLEX --> SELECT
    NO_READING --> SELECT
    DONE --> [*]
```

**Noise robustness** has three layers:

1. **Scalar Kalman filter** (random-walk model, Q = 0.5, R = σ² = 1). Steady-state gain 0.5:
   the estimate's standard deviation drops to ≈0.58 σ with about two samples of lag.
2. **Hysteresis:** ±1.5 °C around every level boundary; entering a reflex level uses only ±0.5 °C
   (fail-safe).
3. **Confirmation counter:** a new level must be seen 4 times in a row (0.2 s). Graspable levels
   are decided only after 20 samples at probing height.

`ros2 run ra4_thermal thermal_noise_study` compares the layers on objects placed just beyond each
boundary (2400 trials per condition):

| Condition | Configuration | Wrong decisions | False reflexes | Missed reflexes |
|---|---|---|---|---|
| 3.5 °C from boundary, σ = 2 °C | raw reading | 5.29 % | 79 | 0 / 600 |
| | filtered (any layer set) | 0 % | 0 | 0 / 600 |
| 2 °C from boundary, σ = 1 °C | raw reading | 2.67 % | 31 | 0 / 600 |
| | Kalman only | 0.12 % | 3 | 0 / 600 |
| | Kalman + symmetric hysteresis + confirm | 0.38 % | 0 | 4 / 600 |
| | **default (narrow reflex hysteresis)** | **0.25 %** | **0** | **0 / 600** |

### Grasping and transport (`object_carrier`)

The jaws are real revolute joints and close until the pads touch the object; the closing angle is
computed from the jaw geometry by bisection (≈27° for a 25 mm radius). The object itself is
carried kinematically: `object_carrier` places it at the grasp point every 100 ms through the
Gazebo `set_pose` service. Gripper, palm and task objects have no collision geometry (the objects
are static), and the jaw joint limits are 0.1 rad wider than the command range, so the solver is
never asked to push a velocity-driven joint into a hard stop or a static body.

### Live control panel (`thermal_visualizer`)

![Thermal control panel](docs/media/thermal_panel.png)

Synchronised with the simulation clock: current reading and Kalman estimate, pause/step buttons
for Gazebo, joint angles and jaw opening, a live top view, a temperature–time plot with level bands
and a table of decisions (UI labels are in Turkish).

### Running and experiments

```bash
ros2 launch ra4_thermal thermal_demo.launch.py              # fixed scene + panel
ros2 launch ra4_thermal thermal_demo.launch.py seed:=3      # random, reproducible placement
ros2 run ra4_thermal thermal_experiments                    # seeds 1..5, summary at the end
ros2 run ra4_thermal thermal_noise_study                    # ablation above, no ROS needed
```

Scenes contain 8 objects (2 very hot, 2 very cold, 2 warm, 1 cold, 1 hot) on a half ring in front
of the robot (0.34–0.50 m, ±95°, ≥ 0.17 m apart). Example evaluator output (seed 1, Gazebo):
**8/8 correctly classified, 8/8 correct actions, 139.2 s** of simulated time.

## Stage 3 — 2D occupancy-grid mapping

RA4 Rover is driven by keyboard through an apartment with rooms and corridors. A **hand-written**
`occupancy_mapper` node builds the map (no slam_toolbox, Cartographer or gmapping) and publishes
it on `/map` as `nav_msgs/OccupancyGrid`. The pose is known: Gazebo's ground-truth pose
(`OdometryPublisher`, `/ground_truth/odom`) is used, and the lidar is noise-free.

| RA4 Rover | |
|---|---|
| Body | 0.32 × 0.24 × 0.08 m, 3 kg |
| Drive | Two driven wheels (r = 0.05 m, track 0.30 m) + frictionless casters; Gazebo `DiffDrive` on `/cmd_vel` |
| Lidar | `gpu_lidar`, 360°, 360 beams (1°), 0.12–8 m, 10 Hz, 0.16 m above the floor |

**World.** A 12 m × 8 m apartment of my own design: an east–west corridor, a living room, bedroom
and study (with a connecting door that closes a loop), a kitchen and a large lounge, 10 furniture
boxes and 2 columns. [`apartment.layout.yaml`](src/ra4_mapping/worlds/apartment.layout.yaml) is
the single source: `ros2 run ra4_mapping make_world` generates both the Gazebo world and the
ground-truth map (0.05 m), so the reference map matches the simulated walls exactly.

### Algorithm (`grid_mapping.py`)

Each cell stores the log-odds of being occupied, $l = \log\frac{p}{1-p}$, starting at 0 (unknown).
For every beam, the cells from the lidar to the beam's end are found with **Bresenham**:

| Cell | Update | Meaning |
|---|---|---|
| Cells the beam passes through | $l \leftarrow l - 0.25$ | **free** evidence |
| Cell where the beam ends (hit) | $l \leftarrow l + 0.85$ | **occupied** evidence |
| Beam without a hit (≥ 8 m or +∞) | free up to 8 m, no occupied cell | open space |
| NaN or shorter than `range_min` | ignored | invalid reading |
| Never observed | untouched | **unknown** (−1) |

Each cell is updated at most once per scan, a cell seen both free and occupied in the same scan
counts as occupied, and $l$ is clamped to $[-4, 4]$. Free evidence is deliberately weaker than
occupied evidence: grazing beams cross the free part of wall cells, and with −0.40 the walls thin
out (variant D below). Saved maps are trinary: $p \ge 0.65$ occupied, $p \le 0.25$ free.

### Running

```bash
# terminal 1: world + mapper + RViz (record:=true also records a bag of the drive)
ros2 launch ra4_mapping mapping.launch.py record:=true
# terminal 2: drive (i forward, j/l turn, k stop)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=false

cd ~/ra4_results/mapping
ros2 run nav2_map_server map_saver_cli -f map_nav2 --ros-args -p save_map_timeout:=10.0
ros2 run ra4_mapping save_map -f map                # same PGM/YAML format
ros2 run ra4_mapping map_compare map.yaml           # metrics + difference image
ros2 run ra4_mapping map_from_bag surus_<date>      # re-map the recorded drive with 5 parameter sets
```

### Results

| Live map in RViz | Difference to ground truth |
|---|---|
| ![Map in RViz](docs/media/map_rviz.png) | ![Difference image](docs/media/map_diff.png) |

Difference image: black correct obstacle, red false obstacle, blue missed obstacle surface,
orange occupied cell mapped as free, yellow unexplored free space, grey unknown.

Live drive (ground truth re-rasterised on the map's own grid, 1-cell tolerance for obstacles):

| Coverage | Free accuracy | Occupied precision | Occupied recall | F1 | Cell accuracy | Mean / max error |
|---|---|---|---|---|---|---|
| 0.998 | 0.983 | 1.000 | 0.934 | 0.966 | 0.977 | 1.78 / 25.5 cm |

Only 9 of 3097 occupied cells are more than 10 cm from a real surface; they sit in 2.5 cm gaps
between furniture and walls, which the lidar sees through but a 5 cm ground-truth grid cannot represent.

Parameter study on a recorded 9-minute drive (5218 scans; precision 1.000 and coverage
0.996–0.998 in every variant):

| Variant | Free accuracy | Occupied recall | F1 | Cell accuracy | Mean error | ms/scan |
|---|---|---|---|---|---|---|
| A default (0.05 m, 8 m, $l_{free}$ −0.25) | 0.987 | 0.932 | 0.965 | 0.978 | 1.25 cm | 4.8 |
| B 0.10 m cells | 0.972 | 0.964 | 0.982 | 0.960 | 1.98 cm | 3.5 |
| C 3.5 m range | 0.996 | 0.939 | 0.968 | 0.985 | 0.81 cm | 4.4 |
| D $l_{free}$ −0.40 | 0.977 | 0.875 | 0.933 | 0.970 | 1.15 cm | 5.2 |
| E aggressive ($l_{occ}$ 2, $l_{free}$ −1, clamp ±2) | 0.972 | 0.793 | 0.884 | 0.969 | 1.18 cm | 4.9 |

B's higher F1 is an artefact of the tolerance (one cell = 10 cm there). D and E show why free
evidence must stay weaker than occupied evidence.

## The math, step by step

Line numbers refer to the current `final` branch. On GitHub, append `#L154-L156` to a file URL to
highlight those lines.

### Mapping: how one lidar beam reaches the map

Paths below are under `src/ra4_mapping/ra4_mapping/`.

**1. Heading from the quaternion** (`occupancy_mapper.py` 74–77, `grid_mapping.py` 209–210).

```math
\psi = \mathrm{atan2}\big(2(q_w q_z + q_x q_y),\ 1 - 2(q_y^2 + q_z^2)\big)
```

**2. Pose at the scan time** (`grid_mapping.py` 235–254). Scan and pose messages do not arrive
together, so the pose is interpolated between the two neighbouring poses; the angle difference is
wrapped to (−180°, 180°]. Scans with no pose within 0.1 s are skipped.

```math
w = \frac{t - t_0}{t_1 - t_0},\quad x = x_0 + w(x_1 - x_0),\quad y = y_0 + w(y_1 - y_0),\quad
\psi = \psi_0 + w\,\mathrm{atan2}\big(\sin(\psi_1-\psi_0),\ \cos(\psi_1-\psi_0)\big)
```

**3. Lidar pose in the map** (`grid_mapping.py` 201–206). The lidar sits 8 cm ahead of the robot
centre ($l_x = 0.08,\ l_y = 0,\ l_\psi = 0$ in `config/rover.yaml`):

```math
x_s = x + l_x\cos\psi - l_y\sin\psi,\qquad y_s = y + l_x\sin\psi + l_y\cos\psi,\qquad \psi_s = \psi + l_\psi
```

**4. Polar to Cartesian** (`grid_mapping.py` 142 and 154–156). A `LaserScan` gives only a range
$r_i$ per beam; the angle follows from the beam index: $\theta_i$ = `angle_min` + $i$ · `angle_increment`
($-\pi$, 1°, 360 beams). In the lidar frame $x_L = r_i\cos\theta_i$, $y_L = r_i\sin\theta_i$; rotating
by $\psi_s$ and translating by $(x_s, y_s)$ collapses, via the angle-sum identities, into:

```math
x_e = x_s + r_i\cos(\psi_s + \theta_i),\qquad y_e = y_s + r_i\sin(\psi_s + \theta_i)
```

**5. Metres to cells** (`grid_mapping.py` 122–124), with grid origin $(x_0, y_0) = (-7, -5)$ m and
cell size $\Delta = 0.05$ m:

```math
c_x = \left\lfloor \frac{x - x_0}{\Delta} \right\rfloor,\qquad c_y = \left\lfloor \frac{y - y_0}{\Delta} \right\rfloor
```

**6. Bresenham** (`grid_mapping.py` 91–108) walks the cells from the lidar cell to the end cell
using integer additions only; `err` tracks how far the drawn cells deviate from the true line.

**7. Free and occupied sets** (`grid_mapping.py` 146–167). For a hit, the last cell goes to the
occupied set (164) and every earlier cell to the free set (166). Line 167 removes from the free
set any cell that was also hit in the same scan.

**8. Log-odds update and clamp** (`grid_mapping.py` 168–177): free cells $+(-0.25)$, occupied
cells $+0.85$, then clamp to $[-4, 4]$.

**9. Probability and `/map`** (`grid_mapping.py` 182–189, `occupancy_mapper.py` 98–110):
$p = 1 - 1/(1 + e^{l})$, published as round(100·p), −1 if never observed; row-major index
$c_y \cdot 280 + c_x$.

**Worked example.** Robot at (1.20, −0.50) m facing 30°; beam 120 hits a wall at 2.00 m (verified by
running `update()` on a scan containing only this beam).

| Step | Calculation | Result |
|---|---|---|
| Lidar pose | $1.20 + 0.08\cos 30°$; $-0.50 + 0.08\sin 30°$ | (1.2693, −0.4600) m, ψ_s = 30° |
| Beam angle | $-180° + 120\cdot 1°$ | −60° |
| End point, lidar frame | $2\cos(-60°)$; $2\sin(-60°)$ | (1.000, −1.732) m |
| End point, map frame | $1.2693 + 2\cos(-30°)$; $-0.46 + 2\sin(-30°)$ | (3.0013, −1.4600) m |
| Cells | $\lfloor 165.39\rfloor, \lfloor 90.8\rfloor$ → $\lfloor 200.03\rfloor, \lfloor 70.8\rfloor$ | (165, 90) → (200, 70) |
| Bresenham | (165,90) → (166,89) → (167,89) → … → (200,70) | 36 cells: 35 free, 1 occupied |
| Log-odds → p → `/map` | free −0.25 → 0.438 → 44; hit +0.85 → 0.701 → 70 | index 70·280 + 200 = 19800 |

A single hit already makes a cell occupied ($p \ge 0.65 \Leftrightarrow l \ge 0.62$); a cell needs
five free observations to become free ($p \le 0.25 \Leftrightarrow l \le -1.10$).

### Thermal sensing: from joint angles to a temperature reading

**1. Forward kinematics** (`src/ra4_control/ra4_control/kinematics.py` 118–135) gives tool0's
position and the tool axis $z_{\text{tool}}$:

```math
T = \mathrm{Trans}(0,0,h_0)R_z(q_1)\ \mathrm{Trans}(0,0,h_1)R_y(q_2)\ \mathrm{Trans}(0,0,l_2)R_y(q_3)\ \mathrm{Trans}(0,0,l_3)R_y(q_4)\ \mathrm{Trans}(0,0,l_4)
```

**2. Sensor point** (`kinematics.py` 156–163): $p_s = p_{\text{tool0}} + 0.012 \cdot z_{\text{tool}}$ (palm face).

**3. Distance to a cylinder** (`src/ra4_thermal/ra4_thermal/thermal_core.py` 258–269):

```math
d_r = \max\!\big(0,\ \sqrt{(x_s-x_o)^2+(y_s-y_o)^2} - R\big),\qquad
d_z = \begin{cases} z_s - z_{\text{top}} & z_s > z_{\text{top}} \\ z_{\text{bottom}} - z_s & z_s < z_{\text{bottom}} \\ 0 & \text{beside} \end{cases},\qquad
d = \sqrt{d_r^2 + d_z^2}
```

**4. Reading** (`thermal_core.py` 293–304): invalid if $d > 0.12$ m, otherwise
$T = T_{\text{amb}} + (T_{\text{obj}} - T_{\text{amb}}) \cdot e^{-d/\lambda} + \mathcal{N}(0, \sigma^2)$.

**5. Kalman filter** (`thermal_core.py` 322–331):

```math
P^- = P + Q,\qquad K = \frac{P^-}{P^- + R},\qquad x \leftarrow x + K(z - x),\qquad P \leftarrow (1-K)P^-
```

**Worked example.** A 76.5 °C object at (0.40, 0.10) m (radius 0.025 m, height 0.07 m), arm in the
probing pose q = (14.04°, 56.37°, 89.50°, 34.13°): q2+q3+q4 = 180° so the sensor looks straight down;
r = 0.4123 m, tool0 = (0.400, 0.100, 0.102) m, sensor = (0.400, 0.100, 0.090) m, d = 0.020 m,
T = 22 + 54.5 · e^(−1/3) = **61.05 °C**. Four noisy readings 61.8, 60.2, 62.0, 60.7 give Kalman gains
0.600, 0.524, 0.506 and estimates 61.80 → 60.84 → 61.45 → 61.07 °C, within 0.02 °C of the true value.

### Where each calculation lives

| Calculation | File | Lines |
|---|---|---|
| **Thermal sensing** | | |
| Read joint angles | `ra4_thermal/virtual_thermo_sensor.py` | 70–73 |
| Homogeneous transforms (Trans, R_z, R_y) | `ra4_control/kinematics.py` | 81–100 |
| Forward kinematics (matrix product); closed form | `ra4_control/kinematics.py` | 118–135; 142–149 |
| Sensor point | `ra4_control/kinematics.py`; call in `virtual_thermo_sensor.py` | 156–163; 78 |
| Closed-form inverse kinematics | `ra4_control/kinematics.py` | 165–207 |
| Distance to a cylinder; nearest object | `ra4_thermal/thermal_core.py` | 258–269; 285–291 |
| Temperature model and Gaussian noise | `ra4_thermal/thermal_core.py` | 293–304 |
| Invalid reading (NaN, variance 0) | `ra4_thermal/virtual_thermo_sensor.py` | 79–91 |
| Kalman filter | `ra4_thermal/thermal_core.py` | 322–331 |
| Hysteresis and confirmation | `ra4_thermal/thermal_core.py` | 366–390 |
| Reflex / grasp decision | `ra4_thermal/thermal_core.py` | 423–437 |
| `NO_READING` timeout | `ra4_thermal/thermal_reflex.py` | 560–565 |
| **Mapping** (`ra4_mapping/`) | | |
| Pose message | `occupancy_mapper.py` | 74–77 |
| Quaternion → yaw | `grid_mapping.py` | 209–210 |
| Pose interpolation | `grid_mapping.py` | 235–254 |
| Lidar pose in the map | `grid_mapping.py`; call in `occupancy_mapper.py` | 201–206; 93 |
| Beam angle | `grid_mapping.py` | 142 |
| Hit / max-range / invalid beams | `grid_mapping.py` | 146–150 |
| Polar → Cartesian | `grid_mapping.py` | 154–156 |
| Metres → cells | `grid_mapping.py` | 122–124 |
| Bresenham | `grid_mapping.py` | 91–108 |
| Free / occupied sets | `grid_mapping.py` | 159–167 |
| Log-odds update and clamp | `grid_mapping.py` | 168–177 |
| Probability and `/map` values | `grid_mapping.py` | 182–189 |
| `/map` message | `occupancy_mapper.py` | 98–110 |
| Saving: trinary map and PGM | `map_io.py` | 21–41 |
| Evaluation metrics; obstacle surface and tolerance | `map_eval.py` | 60–89; 23–47 |

## Design decisions

- **Measured end-effector pose comes from the physics engine** (`PosePublisher` →
  `/ra4/gz_link_poses` → `ee_pose_publisher`). A TF-based comparison would always show ~0 error
  because TF uses the same URDF; the physics pose also includes controller tracking error.
- **Trajectories are re-timed to the joint velocity limits** before sending, so fast reflexes run
  as fast as the joints allow without tripping the controller's limiter.
- **Camera at 320×240, 10 Hz and shadows off** keep software rendering usable in a VM.
- **Ground truth is regenerated on the evaluated map's grid**, so maps at different resolutions
  are compared fairly.

## Troubleshooting

- **"Another world of the same name is running"**: an old Gazebo server is still alive.
  `pkill -9 -f gz-sim-main; pgrep -af gz` (should print nothing), then start again.
- **`[gazebo-1] Killed` before the world loads**: the OS ran out of memory. Close large
  programs in the VM and start again (`sudo dmesg | grep -i "killed process"` confirms it).
- **`Command of at least one joint is out of limits`**: harmless; ros2_control limits a command
  that asks for more than the joint velocity limit and logs it as an error.
- **The arm disappears in Gazebo**: the physics solver diverged (NaN joint angles). The nodes log
  `Eklem acilari gecersiz (NaN/inf)` and ignore those values; restart the simulation.
- Keep ROS traffic local to the machine: `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.

## License

MIT
