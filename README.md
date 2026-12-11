# RM_Nav_GazeboSimulator

Gazebo simulation environments for RoboMaster navigation development. The repository is organized into three branches, each tailored to a different system environment and level of fidelity:

| Branch | OS | ROS 2 | Gazebo | Description |
|--------|----|-------|--------|-------------|
| `main` | Ubuntu 22.04 | Humble | Ignition Fortress | Full omni-wheel sentry + RM referee system simulation, built on the [Polar Bear team](https://github.com/SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator) open-source framework |
| `simple` | Ubuntu 22.04 | Humble | Ignition Fortress (`ignition-gazebo6`) | Lightweight omni-wheel simulation |
| `v24` | Ubuntu 24.04 | Jazzy | Gazebo Harmonic (`gz-sim8`) | Lightweight omni-wheel simulation for Ubuntu 24.04 |

The clone defaults to `main`. Switch to a lightweight branch if you don't need the full RoboMaster simulation:

```bash
git switch simple   # Ubuntu 22.04 lightweight
git switch v24      # Ubuntu 24.04 lightweight
```

> The original guide in this repository, [仿真指南.md](仿真指南.md), is written in Chinese and contains the complete reference (topic dumps, IMU samples, joint states, etc.).

## `main` branch: Polar Bear framework-based simulation

### Upstream attribution

This branch is derived from the open-source project
[SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator](https://github.com/SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator.git)
maintained by the **SMBU Polar Bear Robotics Team** (北极熊战队). It is not written from scratch: the simulator, robot description, RMOSS (RoboMaster Open Source Series) modules, and referee-system integration come from that framework. This repository adapts and extends it for our navigation pipeline.

Included packages:

- `rmu_gazebo_simulator` — top-level bringup, worlds, referee system, spawn logic
- `pb2025_robot_description` — Polar Bear 2025 robot description (URDF/xacro)
- `rmoss_core` — `rmoss_base`, `rmoss_cam`, `rmoss_core`, `rmoss_projectile_motion`, `rmoss_util`
- `rmoss_gazebo` — `rmoss_gz_base`, `rmoss_gz_bridge`, `rmoss_gz_cam`, `rmoss_gz_plugins`
- `rmoss_gz_resources` — RoboMaster referee-system models and RMUA standard robot SDF models
- `rmoss_interfaces` — shared `.msg` / `.srv` / `.action` definitions
- `sdformat_tools` — SDF parsing utilities

### Environment

- Ubuntu 22.04
- ROS 2 [Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
- Ignition [Fortress](https://gazebosim.org/docs/fortress/install_ubuntu/)

### Build

```bash
pip install xmacro

mkdir -p ~/ros_ws/src
cd ~/ros_ws
git clone -b main https://github.com/fffcr/RM_Nav_GazeboSimulator.git src
rosdep install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### Run

```bash
# Navigation version
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py

# Embedded / electronics version
ros2 launch rmu_gazebo_simulator bringup_sim_embedded.launch.py
```

> [!NOTE]
> Click the orange **Start** button in the lower-left corner of the Gazebo window to activate the simulation.

### World selection

Edit `world` in `rmu_gazebo_simulator/config/gz_world.yaml`. Available worlds:

- `rmul_2024`
- `rmuc_2024`
- `rmul_2025`
- `rmuc_2025`
- `empty`

Robot names, colors, and spawn poses are configured in the same file.

### Sim time

The `header.stamp` of bridged ROS topics (`/chassis_imu`, `/joint_states`, etc.) is controlled by two `use_sim_time` entries in `rmu_gazebo_simulator/launch/spawn_robots.launch.py`:

| Node | Line | Effect |
|------|------|--------|
| `robot_state_publisher` | L147 | Timestamps of TF transforms |
| `ros_gz_bridge` (parameter_bridge) | L163 | Timestamps of all bridged topics |

```python
parameters=[
    {"config_file": ...,
     "use_sim_time": True}   # True = simulated time, False = wall-clock time
]
```

> The time shown in the Gazebo GUI is controlled by `<sim_time>true</sim_time>` in `resource/ign/gui.config` and does not affect topic timestamps.

### Interfaces

Lidar-related topics (for navigation):

- `/livox/imu` (inverted)
- `/livox/pose` (inverted)
- `/livox/lidar` (`PointCloud2`, inverted), `frame_id: sentry/yaw_link/lidar_sensor`

Velocity interface:

- `cmd_vel` (accepts velocity in the IMU frame)

Motor and sensor state, e.g.:

```bash
ros2 topic echo /sentry/joint_states --once
ros2 topic echo /sentry/chassis_imu --once
ros2 topic echo /sentry/imu --once
```

Torque control is sent directly to Ignition topics (type `ignition.msgs.Double`, unit N·m):

- `/model/sentry/joint/front_left_wheel_joint/cmd_force`
- `/model/sentry/joint/front_right_wheel_joint/cmd_force`
- `/model/sentry/joint/rear_left_wheel_joint/cmd_force`
- `/model/sentry/joint/rear_right_wheel_joint/cmd_force`
- `/model/sentry/joint/gimbal_yaw_joint/cmd_force`
- `/model/sentry/joint/gimbal_pitch_joint/cmd_force`

### Test commands

```bash
# Chassis motion (translation and rotation)
ros2 run rmoss_gz_base test_chassis_cmd.py --ros-args -r __ns:=/sentry/robot_base -p v:=0.3 -p w:=0.3

# Gimbal (absolute angle control)
ros2 run rmoss_gz_base test_gimbal_cmd.py --ros-args -r __ns:=/sentry/robot_base

# Shooting
ros2 run rmoss_gz_base test_shoot_cmd.py --ros-args -r __ns:=/sentry/robot_base
```

### Referee system

The referee system is launched as part of `bringup_sim.launch.py` (`referee_system.launch.py`) and configured through `rmu_gazebo_simulator/config/referee_system_1v1.yaml`.

### License

The bundled packages retain their upstream licenses — Apache-2.0 for the RMOSS and simulator packages, and MIT for `pb2025_robot_description`. Refer to the individual `package.xml` files and the upstream [rmu_gazebo_simulator](https://github.com/SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator) project for details.
