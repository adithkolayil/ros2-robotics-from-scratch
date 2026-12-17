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

```bash
# unit tests
cd my_robot_control && python3 -m pytest test -v
# tuning playground (heading step response)
python3 python_basics/pid_playground.py
# in simulation: Terminal 1 sim, Terminal 2 odometry, then
ros2 run my_robot_control go_to_goal --ros-args -p use_sim_time:=true
# click "2D Goal Pose" in RViz
```
