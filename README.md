# ROS 2 Robotics from Scratch

Building the core pieces of a mobile-robot navigation stack myself (kinematics, control,
localization, mapping and planning), first in plain Python and then as ROS 2 nodes on a
custom differential-drive robot simulated in Gazebo.

**Stack:** Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic · RViz2 · Python

| # | Topic | Package / folder | Status |
|---|---|---|---|
| 1 | Differential-drive kinematics & odometry | `python_basics/`, `my_robot_description/` | 🚧 in progress |
| 2 | PID control | – | ⏳ |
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
