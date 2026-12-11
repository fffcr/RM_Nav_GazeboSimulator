# RM_Nav_GazeboSimulator — `v24` branch

Lightweight omni-wheel Gazebo simulation for RoboMaster navigation development, targeting **Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic**.

The robot is an X-configuration four-omni-wheel chassis in the corridor scene [world/corridor.sdf](world/corridor.sdf), equipped with a 360° lidar and a static occupancy grid map. It is intended for fast iteration on navigation algorithms without the overhead of the full RoboMaster simulation.

This branch is the Ubuntu 24.04 counterpart of the `simple` branch: same lightweight scene and interfaces, ported from Ignition Fortress to Gazebo Harmonic (`gz-sim8`).

> For the full-fidelity simulation (omni-wheel sentry + referee system), use the `main` branch. For Ubuntu 22.04, use the `simple` branch.

## Branch overview

| Branch | OS | ROS 2 | Gazebo | Description |
|--------|----|-------|--------|-------------|
| `main` | Ubuntu 22.04 | Humble | Ignition Fortress | Full omni-wheel sentry + RM referee system (Polar Bear framework) |
| `simple` | Ubuntu 22.04 | Humble | Ignition Fortress (`ignition-gazebo6`) | Lightweight omni-wheel simulation |
| `v24` | Ubuntu 24.04 | Jazzy | Gazebo Harmonic (`gz-sim8`) | Lightweight omni-wheel simulation for Ubuntu 24.04 |

The original Chinese guide, [仿真指南.md](仿真指南.md), contains the same information plus example outputs.

## 1. Environment

| Branch | OS | ROS 2 | Gazebo |
|--------|----|-------|--------|
| `v24` | Ubuntu 24.04 | Jazzy | Gazebo Harmonic (`gz-sim8`) |

Install dependencies:

```bash
sudo apt install ros-$ROS_DISTRO-ros-gz \
                 ros-$ROS_DISTRO-nav2-map-server \
                 ros-$ROS_DISTRO-xacro
```

## 2. Build

```bash
mkdir -p ~/ros_ws/src
cd ~/ros_ws
git clone -b v24 https://github.com/fffcr/RM_Nav_GazeboSimulator.git src
rosdep install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 3. Run

```bash
ros2 launch sim_environment gazebo_omni.launch.py
```

> `gazebo.launch.py` starts the differential-drive variant. Use `gazebo_omni.launch.py` for the omni-wheel robot.
>
> This branch uses Gazebo Harmonic, so commands are `gz ...` instead of `ign ...`.

## 4. Interfaces

### 4.1 ROS topics

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/cmd_vel` | `geometry_msgs/Twist` | ROS → Gazebo | Chassis velocity; uses `linear.x`, `linear.y`, `angular.z` |
| `/odom` | `nav_msgs/Odometry` | Gazebo → ROS | Odometry |
| `/scan` | `sensor_msgs/LaserScan` | Gazebo → ROS | Lidar, 10 Hz, 360°, range 0.05–40 m, `frame_id: camera_link` |
| `/joint_states` | `sensor_msgs/JointState` | Gazebo → ROS | Four omni-wheel joints |
| `/clock` | `rosgraph_msgs/Clock` | Gazebo → ROS | Simulated time |
| `/map` | `nav_msgs/OccupancyGrid` | Published | Static corridor map, resolution 0.05 m |
| `/cmd_vel_marker` | `visualization_msgs/Marker` | Published | Velocity arrow shown in RViz |

Topic mapping is configured in [config/bridge_topics.yaml](config/bridge_topics.yaml).

### 4.2 TF

```
map --(static, identity)--> odom --(Gazebo ground truth, 50 Hz)--> base_footprint
                                                              |
                                                              v
                                                          base_link
                                                     /      |      \
                                          fl/fr/rl/rr     camera_link
                                           _wheel_link     (LaserScan)
```

- `map → odom`: static identity transform (the two coincide when there is no localization)
- `odom → base_footprint`: published from the Gazebo ground-truth pose by `odom_to_tf.py`
- `base_footprint → base_link → ...`: published by `robot_state_publisher` from the URDF

### 4.3 Control examples

```bash
# Forward + yaw (omni wheels accept x and y velocity simultaneously)
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.3, y: 0.0}, angular: {z: 0.3}}"

# Stop
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}"
```

### 4.4 Gazebo-side topics

This branch uses Gazebo Harmonic, so the debugging commands are `gz topic` (on `simple`, use `ign topic`):

```bash
gz topic -l                                   # list all Gazebo topics
gz topic -e -t /model/my_robot/cmd_vel        # inspect velocity sent to the simulator
gz topic -e -t /scan -n 1                     # inspect raw lidar data
```

## 5. Troubleshooting

### 5.1 Gazebo fails to activate / freezes

If clicking **Start** (activate) in the lower-left corner fails or the interface hangs, the common cause is that the robot's **collision uses a mesh with too many triangles** (STL / DAE). Gazebo generates a collision body for every triangle, and too many faces will stall it.

Recommendation: use the mesh only for `visual` and replace the `collision` geometry with simple primitives (`box`, `cylinder`, `sphere`):

```xml
<link name="base_link">
  <visual>
    <geometry>
      <mesh filename="package://xxx/meshes/base.dae"/>
    </geometry>
  </visual>
  <collision>
    <geometry>
      <box size="0.5 0.5 0.2"/>   <!-- bounding box instead of a high-poly mesh -->
    </geometry>
  </collision>
</link>
```

### 5.2 `/scan` has no data or a wrong `frame_id`

`ros_gz_bridge` publishes the lidar on `/scan_raw` first; `fix_scan_frame.py` then corrects the `frame_id` and republishes to `/scan`. Check in order:

```bash
ros2 node list | grep fix_scan_frame
ros2 topic echo /scan_raw --once
ros2 topic echo /scan --once
```

If `frame_id` is not `camera_link`, check the `frame_id` parameter of `fix_scan_frame` in the launch file.

### 5.3 `/odom` has no data

The Gazebo topic configured in `bridge_topics.yaml` is `/model/my_robot/odometry`. First confirm the plugin's actual topic name:

```bash
gz topic -l | grep -i odometry
```

If it does not match, update `gz_topic_name` in [config/bridge_topics.yaml](config/bridge_topics.yaml) and relaunch.

### 5.4 Lidar/robot does not move in RViz or TF errors appear

- Confirm `/clock` is published and all nodes use `use_sim_time:=true`;
- Confirm `odom_to_tf.py` is running (it provides `odom → base_footprint`);
- If the robot moves in Gazebo but not in RViz, the issue is usually TF timestamps or the `map → odom` transform.

### 5.5 No `/map`, or map_server not activated

The launch file runs `configure` + `activate` automatically after `/clock` appears. If the map is still missing, activate it manually:

```bash
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
ros2 topic echo /map --once
```

### 5.6 Robot does not move or wheels slip

- Check whether `/cmd_vel` has data and whether Gazebo receives `/model/my_robot/cmd_vel`;
- Check the friction coefficients (`mu1`, `mu2`, `fdir1`) and velocity-loop PID (`pid_p`, etc.) in [urdf/omni_robot/mobile_base_gazebo.xacro](urdf/omni_robot/mobile_base_gazebo.xacro);
- After changing these parameters, just relaunch — no need to rebuild the C++ plugin.

## License

The `sim_environment` package is licensed under GPL-3.0.
