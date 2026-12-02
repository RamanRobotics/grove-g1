# MoveIt 2 on the real 23-DOF G1 (ros2_control over the upper-body bridge topics)

This guide explains how MoveIt goals reach the real Unitree G1 23-DOF arms, what was changed to make
that work, and how to verify it, starting with a dry run on your PC and ending on the robot.

It follows the pattern of MoveIt's
[Isaac Sim Panda tutorial](https://moveit.picknik.ai/main/doc/how_to_guides/isaac_panda/isaac_panda_tutorial.html):
a ros2_control hardware interface that just reads and writes `sensor_msgs/JointState` topics. Here
the other side of those topics is `g1_upper_body_bridge` instead of Isaac Sim.

---

## 1. The big picture

```
                        (already running: g1_full_bringup.launch.py)
 /lowstate ──► g1_joint_state_publisher ──► /joint_states (23 joints) ──► robot_state_publisher ──► /tf
                                                   │                          │
                                                   │                          └──► /robot_description
                                                   ▼                                 (URDF + <ros2_control>)
 ┌──────────────── g1_23dof_real.launch.py (new) ───────────────────────────────────────┐
 │                                                 │                                    │
 │  RViz MotionPlanning / send_arm_goal.py         │                                    │
 │            │ MoveGroup action                   │                                    │
 │            ▼                                    ▼                                    │
 │      move_group  ── FollowJointTrajectory ──► arm_trajectory_controller (JTC)        │
 │      (plans with /joint_states)                 │ position cmds  ▲ position/velocity │
 │                                                 ▼                │                   │
 │                   ros2_control_node: G1UpperBodyTopicSystem      │                   │
 │                   (joint_state_topic_hardware_interface)         │                   │
 └──────────────────────────────┬──────────────────────────────────┼───────────────────┘
                                │ write()                          │ read()
                                ▼                                  │
                  /upper_body/joint_command           /upper_body/joint_states
                                │                                  ▲
                                ▼                                  │
                         g1_upper_body_bridge (must be ENGAGED) ───┘
                                │  rate limit 0.5 rad/s, clamp to limits - 0.1 rad
                                ▼
                            /arm_sdk ──► robot arms
```

* **`joint_state_topic_hardware_interface`** (the renamed `topic_based_ros2_control`) is a generic
  ros2_control `SystemInterface`:
  * `read()`: copies the latest `/upper_body/joint_states` message into the state interfaces,
    matching **joint names exactly**.
  * `write()`: publishes every joint that has a command interface as one `JointState` on
    `/upper_body/joint_command`, using the URDF names.
* **`arm_trajectory_controller`** is a standard `JointTrajectoryController`. It interpolates MoveIt's
  trajectory at 100 Hz and writes position commands.
* **`move_group`** uses the existing 23-DOF config (`g1_23dof_dummy.srdf`, `kinematics_23dof.yaml`,
  `joint_limits_23dof_dummy.yaml`, `moveit_controllers_23dof_dummy.yaml`). That config already
  expects a `FollowJointTrajectory` controller named `arm_trajectory_controller`.
* The **bridge** is unchanged in role. It is still the only thing that talks to `/arm_sdk`, and it
  still does the engage/release ramp, rate limiting and joint-limit clamping. MoveIt is just one
  more client of `/upper_body/joint_command`.

---

## 2. What was changed and why

### 2.1 `g1_hardware_bringup/urdf/g1_23dof.urdf`

| Change | Why |
|---|---|
| `xmlns:xacro=...` on `<robot>` | The file has an unused `<xacro:macro name="g1_sensor_frames">` block near the end. `robot_state_publisher` (fed with `cat`) ignores it, but `xacro`, which MoveIt's `MoveItConfigsBuilder` runs on every description, failed with `unbound prefix`. Declaring the namespace makes the file valid for xacro. The macro is never instantiated, so the robot model is unchanged. |
| `left_hand_tip` / `right_hand_tip` fixed frames (0.15 m along +x of `<side>_wrist_roll_rubber_hand`) | The existing SRDF's `left_arm`/`right_arm` groups are chains `torso_link → <side>_hand_tip`. Without these links MoveIt cannot load the SRDF. Same offset as the `dummy` hand in the feature branch's `g1_23dof.urdf.xacro`. |
| `<ros2_control name="G1UpperBodyTopicSystem">` | The hardware definition. Details below. |

The `ros2_control` block:

```xml
<ros2_control name="G1UpperBodyTopicSystem" type="system">
  <hardware>
    <plugin>joint_state_topic_hardware_interface/JointStateTopicSystem</plugin>
    <param name="joint_commands_topic">/upper_body/joint_command</param>
    <param name="joint_states_topic">/upper_body/joint_states</param>
    <param name="trigger_joint_command_threshold">0.001</param>
    <param name="sum_wrapped_joint_states">false</param>
  </hardware>
  <joint name="left_shoulder_pitch_joint">
    <command_interface name="position"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
    <state_interface name="effort"/>
  </joint>
  ... (the 10 arm joints) ...
</ros2_control>
```

Design decisions:

* **Topic name is `/upper_body/joint_command` (singular).** That is what the bridge subscribes to.
* **Only the 10 arm joints.** `write()` publishes every joint with a command interface, and the
  MoveIt groups only contain arm joints. The waist and legs are not MoveIt's to move. The bridge
  holds the waist where it was on engage.
* **position + velocity + effort state interfaces.** The bridge publishes all three fields, and
  the plugin writes every field it receives. A field with no matching state interface makes
  `read()` fail.
* **No `initial_value`.** States stay NaN until the bridge publishes, rather than a fake `0.0`
  that a controller could treat as "hold the arm at zero".
* **No `joint_state_broadcaster`.** `g1_joint_state_publisher` already publishes all 23 joints on
  `/joint_states`. A second publisher on that topic would fight it and would only cover 10 joints.
  MoveIt and `robot_state_publisher` keep using the existing `/joint_states`.
* The block is ignored by `robot_state_publisher` and MoveIt, so nothing else changes.

### 2.2 `g1_hardware_bringup/g1_hardware_bringup/g1_upper_body_bridge.py`

| Change | Why |
|---|---|
| Commands accept URDF names (`left_elbow_joint`) as well as short names (`left_elbow`) | ros2_control publishes URDF names. Old clients (slider GUI, demo, `ros2 topic pub`) keep working. |
| New parameter `publish_urdf_joint_names` (code default `false`, **set `true`** in `config/g1_hardware_bringup.yaml`) | The hardware interface matches `/upper_body/joint_states` names **exactly** against the URDF. Short names would never match, and the controller would see NaN forever. |
| **Non-finite command values are dropped** per joint (NaN/inf position, NaN effort → 0) | **Safety fix.** Before a controller is active, ros2_control command interfaces are NaN, and the plugin publishes them anyway, at 100 Hz. The old code did `clamp(NaN, lo, hi)`, and Python's `max(lo, min(hi, nan))` returns **`hi`**, which drives every joint to its upper limit. This was observed in testing (`nan_values_dropped` counter in the dry run). |

`upper_body_slider_gui.py` and `upper_body_demo.py` strip a `_joint` suffix from incoming state
names, so they work with either naming.

### 2.3 `g1_moveit_config`

| File | Change |
|---|---|
| `launch/g1_moveit_robot.py` | For `robot:=g1_23dof hand:=dummy`, MoveIt now loads `g1_hardware_bringup/urdf/g1_23dof.urdf`. That is the same file `robot_state_publisher` serves and `controller_manager` reads, so planning, TF and control share one model. The `g1_description/urdf/g1_23dof.urdf.xacro` it pointed at before does not exist on this branch. Dex3/O6 still use that xacro. |
| `config/ros2_controllers_23dof_topic.yaml` (new) | `controller_manager` at 100 Hz plus `arm_trajectory_controller` (JTC: position command; position and velocity state; partial-joint goals allowed; goal tolerance 0.2 rad, `goal_time` 3 s). |
| `config/joint_limits_23dof_dummy.yaml` | `default_velocity_scaling_factor: 0.5` and `default_acceleration_scaling_factor: 0.5`. Planned speed is then at most 0.8 × 0.5 = 0.4 rad/s, below the bridge's 0.5 rad/s rate limit, so the arm can follow the trajectory instead of lagging it. |
| `launch/g1_23dof_real.launch.py` (new) | Starts `ros2_control_node` (robot description from the `/robot_description` topic), spawns `arm_trajectory_controller` (**inactive** by default), and includes the existing `move_group.launch.py` and `moveit_rviz.launch.py` with `robot:=g1_23dof hand:=dummy`. `fake_robot:=true` adds the stand-in robot and `robot_state_publisher` for a dry run. |
| `scripts/send_arm_goal.py` (new) | CLI: plan and execute a named posture, joint goal or hand-tip position goal through `/move_action`. |
| `scripts/fake_g1_upper_body.py` (new) | Offline stand-in for the robot side (bridge + joint state publisher) for dry runs. |
| `package.xml`, `CMakeLists.txt` | New dependencies; installs the scripts. |

The plugin package (`ros-${ROS_DISTRO}-joint-state-topic-hardware-interface`) is not in the dev
image: install it with apt (section 3) on every machine that runs `ros2_control_node`, and again
after a container rebuild.

### 2.4 Why goal tolerances matter

Without goal constraints, JTC reports **success** once the trajectory's time is up, even if the arm
never moved, for example when the bridge is not engaged and ignores every command. With
`goal: 0.2` rad and `goal_time: 3.0` s, that case comes back to MoveIt as
`GOAL_TOLERANCE_VIOLATED` → `CONTROL_FAILED`. The tolerance is loose on purpose: the arms track on
position-only gains (kp 40) with no gravity compensation and sag a little. The bridge also clamps
targets 0.1 rad inside the URDF limits, so a goal right at a joint limit will not be reached exactly.

---

## 3. Install and build

Do this wherever you will run `g1_23dof_real.launch.py`: the robot's computer, or your PC on the
same DDS domain as the robot.

```bash
sudo apt install ros-jazzy-joint-state-topic-hardware-interface   # once per machine / container rebuild

cd ~/workspace            # /root/workspace in the dev container
colcon build --symlink-install --packages-select g1_hardware_bringup g1_moveit_config
source install/setup.bash
```

`g1_hardware_bringup` must be **rebuilt and restarted on the robot**, because the URDF and bridge
changed. Otherwise `robot_state_publisher` keeps serving the old URDF (no ros2_control block) and
the bridge keeps publishing short names.

---

## 4. Verify step by step

### Step 0: Dry run with no robot (recommended first)

`fake_robot:=true` also starts `fake_g1_upper_body.py` (a stand-in for the bridge and
`g1_joint_state_publisher`, with the same topics, names and 0.5 rad/s rate limit) and
`robot_state_publisher` with the real URDF. Use an **isolated domain** so nothing it publishes
can reach a real robot on the network:

```bash
export ROS_DOMAIN_ID=77          # in every terminal; any id the robot does not use

# T1: fake robot + robot_state_publisher + ros2_control + MoveIt (+ RViz)
ros2 launch g1_moveit_config g1_23dof_real.launch.py fake_robot:=true   # use_rviz:=false if headless

# T2: activate and send goals
ros2 control switch_controllers --activate arm_trajectory_controller
ros2 run g1_moveit_config send_arm_goal.py --group left_arm  --named ready
ros2 run g1_moveit_config send_arm_goal.py --group right_arm --joints right_elbow_joint=0.6
ros2 run g1_moveit_config send_arm_goal.py --group left_arm  --position 0.25 0.25 0.05
ros2 run g1_moveit_config send_arm_goal.py --group both_arms --named home

# Failure path: the "bridge" stops following -> MoveIt must report CONTROL_FAILED
ros2 param set /fake_g1_upper_body follow_commands false
ros2 run g1_moveit_config send_arm_goal.py --group right_arm --named home   # exits 2, CONTROL_FAILED
```

Expected results (all were observed when this was developed):

| Check | Expected |
|---|---|
| T1 log | `Loaded hardware 'G1UpperBodyTopicSystem' from plugin 'joint_state_topic_hardware_interface/JointStateTopicSystem'`, `Loaded arm_trajectory_controller`, `You can start planning now!` |
| `ros2 control list_hardware_interfaces` | 10 `*/position` command interfaces, 30 state interfaces |
| `ros2 control list_controllers` | `arm_trajectory_controller ... inactive`, then `active` after the switch |
| T1 log (`fake_g1_upper_body`), before activation | `nan_values_dropped` climbing (the NaN commands described in 2.2), arms not moving |
| goals | `Result: SUCCESS`; `ros2 run tf2_ros tf2_echo pelvis left_hand_tip` ≈ `[0.25, 0.25, 0.05]` after the position goal |
| `follow_commands false` | `GOAL_TOLERANCE_VIOLATED` in the T1 log, `Result: CONTROL_FAILED` |

### Step 1: On the robot, read-only (controller inactive)

Robot standing in Main Operation Control (R1+X), people clear, someone on the remote E-stop.

```bash
# robot computer
ros2 launch g1_navigation g1_full_bringup.launch.py        # as usual (rebuilt, see section 3)

# robot or PC, same ROS_DOMAIN_ID / CycloneDDS config as the robot
ros2 launch g1_moveit_config g1_23dof_real.launch.py
```

Check before anything moves:

```bash
ros2 topic echo --once /upper_body/joint_states   # names end in _joint (publish_urdf_joint_names)
ros2 topic echo --once /robot_description | grep -c ros2_control   # >= 1: the new URDF is served
ros2 control list_hardware_interfaces             # 10 command + 30 state interfaces
ros2 control list_controllers                     # arm_trajectory_controller inactive
```

In RViz, the MotionPlanning robot should match the real arm pose. Move an arm by hand while the
bridge is disengaged and watch it follow. Bridge log: `Command ignored: bridge not engaged`
(throttled). This is expected, nothing is engaged yet.

### Step 2: Engage, then activate (order matters)

```bash
ros2 service call /g1_upper_body_bridge/engage std_srvs/srv/Trigger    # arms ramp in, hold pose
ros2 control switch_controllers --activate arm_trajectory_controller   # JTC holds measured pose
```

**Why this order:** on activation JTC holds the pose it measures at that moment. If you activate
first and the arms move before you engage (for example the onboard controller swinging them while
walking), the first command after engaging would pull the arms back to that stale pose, at up to
0.5 rad/s. The launch therefore spawns the controller inactive.

Nothing should move on either call. Watch `ros2 topic echo /upper_body/joint_targets`: the
targets should equal the measured pose.

### Step 3: First motions: small, slow, one arm

```bash
# small joint move, 10% speed
ros2 run g1_moveit_config send_arm_goal.py --group right_arm \
  --joints right_elbow_joint=<current + 0.2> --velocity-scaling 0.1

# a named posture
ros2 run g1_moveit_config send_arm_goal.py --group right_arm --named ready --velocity-scaling 0.1
```

Or use RViz: MotionPlanning → Planning Group `right_arm` → drag the marker or pick a Goal State →
set Velocity/Accel scaling low → **Plan**, inspect the preview → **Execute**.

Things to watch while it runs:

```bash
ros2 topic hz /upper_body/joint_command           # ~100 Hz while the controller is active
ros2 topic echo /arm_trajectory_controller/controller_state   # reference vs feedback, error
ros2 topic echo /upper_body/joint_targets         # what the bridge actually sends to /arm_sdk
```

### Step 4: Hand back

```bash
ros2 control switch_controllers --deactivate arm_trajectory_controller
ros2 service call /g1_upper_body_bridge/release std_srvs/srv/Trigger
```

Always deactivate, then release, before Ctrl+C.

---

## 5. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `controller_manager: Waiting for data on 'robot_description' topic` | `robot_state_publisher` is not running, or is on another DDS domain. |
| `unbound prefix` from xacro, or SRDF errors about `left_hand_tip` | The old URDF is installed. Rebuild `g1_hardware_bringup` and restart the bringup. |
| Controller activates but state stays NaN / JTC refuses goals | `/upper_body/joint_states` still has short names. Set `publish_urdf_joint_names: true` (in the yaml) and restart the bridge. |
| `Result: CONTROL_FAILED`, `GOAL_TOLERANCE_VIOLATED` | Bridge not engaged; target inside the bridge's 0.1 rad limit margin; arm blocked or sagging > 0.2 rad. Check the bridge log for `clamped` / `far from target`. |
| Motion is jerky or lags the plan | Velocity scaling too high for the bridge's 0.5 rad/s limit; keep scaling ≤ 0.5 (default), or raise the bridge's `max_joint_vel` carefully. |
| Arm fights another command source | The slider GUI, `upper_body_demo` or `ros2 topic pub` also publish on `/upper_body/joint_command`. Do not run them while the controller is active. |
| Plugin not found | `apt install ros-jazzy-joint-state-topic-hardware-interface` on the machine running `ros2_control_node`. |

## 6. Limits of this setup

* Five-joint arms: position-only IK (`rotation_scale: 0` in `kinematics_23dof.yaml`). Pose goals'
  orientation is ignored.
* Waist and legs are not planned or commanded. The arms plan in `pelvis`, with whatever torso
  pose `/joint_states` reports.
* Servo is not configured for the 23-DOF robot (`move_group.launch.py` refuses `servo:=true`).
* Tracking quality is bounded by the bridge: kp 40 / kd 1.5, no gravity compensation, 0.5 rad/s.
