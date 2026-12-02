# g1_hardware_bringup

One launch file for the Unitree G1 **23-DoF**:

| Node | In | Out |
|---|---|---|
| `g1_cmd_vel_bridge` | `/cmd_vel` (`geometry_msgs/Twist`) | `/api/<service>/request` |
| `g1_upper_body_bridge` | `/upper_body/joint_command` (`sensor_msgs/JointState`) | `/arm_sdk`, `/upper_body/joint_states`, services `~/engage`, `~/release` |
| `g1_joint_state_publisher` | `/lowstate` | `/joint_states` (all 23 joints), optional IMU `world -> pelvis` TF |
| `robot_state_publisher` | `/joint_states` + `urdf/g1_23dof.urdf` | `/tf`, `/tf_static`, `/robot_description` |

The URDF and meshes are `g1_23dof_rev_1_0` from
[unitree_ros](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/g1_description),
with the mesh paths changed to `package://g1_hardware_bringup/meshes/`.

## Build

```bash
source /opt/ros/<distro>/setup.bash
source ~/unitree_ros2/setup.sh          # provides unitree_api / unitree_hg
cd ~/g1_src && colcon build --packages-select g1_hardware_bringup
source install/setup.bash
```

## Run

```bash
ros2 launch g1_hardware_bringup g1_hardware_bringup.launch.py
# options
ros2 launch g1_hardware_bringup g1_hardware_bringup.launch.py service_name:=loco publish_imu_tf:=true use_rviz:=true
```

| Arg | Default | |
|---|---|---|
| `use_cmd_vel` | `true` | start the walking bridge |
| `use_upper_body` | `true` | start the upper-body bridge |
| `service_name` | `sport` | `loco` on older firmware |
| `auto_engage` | `false` | engage the arms at startup (keep false) |
| `publish_imu_tf` | `false` | `world -> pelvis` rotation from the IMU |
| `use_rviz` | `false` | RViz with the robot model and TF |
| `use_lidar` | `false` | Livox MID-360 driver + `mid360_link -> livox_frame` TF |
| `lidar_config` | `config/MID360_config.json` | driver config (host `192.168.123.164`, lidar `192.168.123.120`) |
| `lidar_xfer_format` | `1` | `1` = CustomMsg on `/livox/lidar` (FAST-LIO), `0` = PointCloud2 on `/livox/lidar` |
| `lidar_frame` | `livox_frame` | frame_id of the points |
| `use_livox` | `false` | CustomMsg -> PointCloud2 on `/livox/points` (needs `lidar_xfer_format:=1`) |
| `params_file` | `config/g1_hardware_bringup.yaml` | other node parameters |
| `urdf` | `urdf/g1_23dof.urdf` | robot model |

Launch arguments override the same keys in the params file.

### Livox MID-360

```bash
ros2 launch g1_hardware_bringup g1_hardware_bringup.launch.py use_lidar:=true use_livox:=true
```

- Run it on the Jetson: the JSON sends lidar data to `192.168.123.164`.
- Needs `livox_ros_driver2` built for ROS 2 and sourced (`source ~/ws_livox/install/setup.bash`).
- The JSON extrinsics are zero, so the points are in the sensor frame. The launch publishes an
  identity `mid360_link -> livox_frame` transform, and the URDF places `mid360_link` on
  `torso_link` (mounted upside down). The cloud then lines up with the robot model in RViz.
  Don't also set the extrinsics in the JSON, or the offset gets applied twice.

## Use

```bash
# walk
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"

# arms: engage, command, release
ros2 service call /g1_upper_body_bridge/engage std_srvs/srv/Trigger
ros2 topic pub --once /upper_body/joint_command sensor_msgs/msg/JointState "{name: [right_elbow], position: [0.5]}"
ros2 run g1_hardware_bringup upper_body_demo --ros-args -p joint:=right_elbow -p amplitude:=0.2
ros2 service call /g1_upper_body_bridge/release std_srvs/srv/Trigger
```

Always call `release` before Ctrl+C on the launch. The ramp-out on shutdown is best effort only.

### MoveIt / ros2_control

`urdf/g1_23dof.urdf` carries a `<ros2_control>` block (`joint_state_topic_hardware_interface`) over
`/upper_body/joint_states` and `/upper_body/joint_command`, plus `left_hand_tip`/`right_hand_tip`
frames for MoveIt. Both are inert for `robot_state_publisher`. For it to match, the bridge publishes URDF
joint names (`publish_urdf_joint_names: true` in `config/g1_hardware_bringup.yaml`). It accepts both
`left_elbow` and `left_elbow_joint` on its command topic, and drops NaN/inf command values (ros2_control
sends NaN before a controller is active). See
[MoveIt on the real 23-DOF G1](../../../docs/guides/moveit-23dof-real-robot.md).
See the main README one folder up for robot modes and the safety checklist.


## Launch all the nodes at once
```
ros2 launch g1_hardware_bringup g1_hardware_bringup.launch.py use_lidar:=true use_livox:=true use_rviz:=true
```
