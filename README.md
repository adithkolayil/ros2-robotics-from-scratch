# ROS 2 Robotics from Scratch

Building the core pieces of a mobile-robot navigation stack myself (kinematics, control,
localization, mapping and planning), first in plain Python and then as ROS 2 nodes on a
custom differential-drive robot simulated in Gazebo.

**Stack:** Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic · RViz2 · Python

| # | Topic | Package / folder | Status |
|---|---|---|---|
| 1 | Differential-drive kinematics & odometry | `python_basics/`, `my_robot_description/`, `my_robot_odometry/` | 🚧 in progress |
| 2 | PID control & go-to-goal | `my_robot_control/`, `python_basics/pid_playground.py` | 🚧 in progress |
| 3 | EKF localization | – | ⏳ |
| 4 | Particle-filter localization | – | ⏳ |
| 5 | Mapping & SLAM | – | ⏳ |
| 6 | A* path planning | – | ⏳ |
| 7 | Full autonomous navigation with Nav2 | – | ⏳ |

## 1. Differential-drive kinematics

Forward kinematics (wheel speeds → body velocity), with wheel radius `r` and wheel separation `L`:

```
v     = r (ω_R + ω_L) / 2
ω     = r (ω_R − ω_L) / L
```

Odometry from encoder increments `Δs_L`, `Δs_R`:

```
Δs = (Δs_R + Δs_L) / 2,   Δθ = (Δs_R − Δs_L) / L
x += Δs·cos(θ + Δθ/2),    y += Δs·sin(θ + Δθ/2),    θ += Δθ
```

```bash
python3 python_basics/diff_drive_sim.py
```

![odometry drift](python_basics/odometry_drift.png)

### View the robot in RViz

```bash
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch my_robot_description display.launch.py
```

### Drive it in Gazebo Harmonic and run my own odometry node

```bash
# Terminal 1: Gazebo + bridge + RViz
ros2 launch my_robot_description sim.launch.py
# Terminal 2: my odometry node
ros2 run my_robot_odometry wheel_odometry --ros-args -p use_sim_time:=true
# Terminal 3: drive with the keyboard
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

```
 Gazebo Harmonic                    ros_gz_bridge                ROS 2
 ┌─────────────────────┐                                ┌───────────────────────┐
 │ DiffDrive plugin    │ ◄── /cmd_vel ───────────────── │ teleop_twist_keyboard │
 │ JointStatePublisher │ ─── /joint_states ───────────► │ wheel_odometry (mine) │ ─► /my_odom, TF odom→base_footprint
 │ OdometryPublisher   │ ─── /ground_truth ───────────► │   (grading only)      │ ─► /path/odom, /path/ground_truth
 └─────────────────────┘                                └───────────────────────┘
```

In RViz the **green** path is the true trajectory and the **orange** path is my odometry estimate.

Unit tests for the odometry maths:

```bash
colcon test --packages-select my_robot_odometry && colcon test-result --verbose
```

## 2. PID control and go-to-goal

`my_robot_control/` contains a discrete PID controller with output limits and anti-windup,
plus a go-to-goal control law (turn toward the goal, then drive while correcting heading).

### Go-to-goal in Gazebo + odometry calibration

The controller drives the robot to goals clicked in RViz ("2D Goal Pose") and stops
within the 5 cm tolerance - but only *in the odom frame*. Comparing my odometry
(orange) with Gazebo's ground truth (green) revealed significant heading drift.

**Investigation**

1. *Hypothesis: wheel slip during fast in-place turns.* Reducing `max_ang` from
   1.5 to 0.4 rad/s helped, but did not remove the drift.
2. *Spin test:* while spinning in place, odometry counted 34.4° every 2 s while the
   robot actually turned 39.7°. The same ratio appeared in all three experiments,
   so the error is **systematic**, not random:

| Measurement | Odometry rotation | True rotation | Ratio |
|---|---|---|---|
| Spin test (per 2 s) | +34.4° | +39.7° | 0.867 |
| Go-to-goal run 1 | −108.3° | −124.6° | 0.869 |
| Go-to-goal run 2 | −79.0° | −91.2° | 0.866 |

3. *Calibration:* effective wheel separation L_eff = 0.30 m × 0.867 ≈ **0.26 m**
   (physical spacing in the URDF stays 0.30 m).

**Result** (two goals, about 7 m driven)

| Run | Setting | Heading error | Position error |
|---|---|---|---|
| 1 | L = 0.30, fast turns | +16.3° | 160 cm |
| 2 | L = 0.30, slow turns | +12.2° | 74 cm |
| 3 | **L = 0.26 (calibrated)** | **+0.7°** | **11.4 cm** |

| Before calibration | After calibration |
|---|---|
| ![before](docs/images/run1_uncalibrated.png) | ![after](docs/images/run3_calibrated.png) |

**Lesson:** systematic errors (wrong L or r) can be calibrated away; the remaining
random errors (slip, noise) still grow slowly over distance, so odometry alone is
not enough. That is what localization with external sensors fixes (next project).

```bash
# unit tests
cd my_robot_control && python3 -m pytest test -v
# tuning playground (heading step response)
python3 python_basics/pid_playground.py
# in simulation: Terminal 1 sim, Terminal 2 odometry, then
ros2 run my_robot_control go_to_goal --ros-args -p use_sim_time:=true
# click "2D Goal Pose" in RViz
```
