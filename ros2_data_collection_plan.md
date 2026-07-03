# ROS2 Franka Data Collection Plan

This project currently uses direct `libfranka` safety probes and OpenPI/OpenVLA-style
runtime scripts. The next layer is a local ROS2 pipeline for keyboard teleoperation
and dataset recording.

## Current machine

- Ubuntu 22.04.5 LTS (`jammy`)
- Recommended ROS2 distribution: Humble
- `ros2` was not installed when this scaffold was created

## Workspace layout

```text
ros2_ws/src/franka_data_collection
  keyboard_joint_teleop      keyboard -> MoveIt Servo JointJog + JSON action
  episode_bag_recorder       keyboard-controlled episode rosbag recorder

datasets/rosbags
  episodes.jsonl             one metadata row per recorded episode

converters
  rosbag_manifest_to_openvla_manifest.py
```

## Install ROS2 Humble and core packages

Follow the official ROS2 Humble Ubuntu installation first, then install the
manipulation dependencies:

```bash
sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  ros-humble-moveit \
  ros-humble-moveit-servo \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-control-msgs \
  ros-humble-rosbag2-storage-mcap \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool
```

Initialize `rosdep` if needed:

```bash
sudo rosdep init || true
rosdep update
```

Or run the project helper after the ROS2 apt repository is configured:

```bash
bash scripts/setup_ros2_humble_franka_ws.sh
```

The helper clones `frankarobotics/franka_ros2` at `v2.5.0` by default, which is
the Humble line observed during planning. Override if needed:

```bash
FRANKA_ROS2_TAG=v2.4.0 bash scripts/setup_ros2_humble_franka_ws.sh
```

## Build the local package

```bash
cd /home/ww/Codes/Franka/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run keyboard teleoperation

First launch a Franka MoveIt Servo stack, either with simulation/mock hardware or
real hardware after the driver is ready. Then:

```bash
ros2 run franka_data_collection keyboard_joint_teleop \
  --ros-args \
  -p joint_velocity:=0.03 \
  -p joint_jog_topic:=/servo_node/delta_joint_cmds
```

Keys:

```text
1..7   select joint
j/l    negative/positive velocity on selected joint
[/]    close/open gripper action marker
space  zero command
q      quit
```

The node publishes:

```text
/servo_node/delta_joint_cmds  control_msgs/JointJog
/teleop/action_json           std_msgs/String
```

The JSON topic is intentionally simple so it can be recorded and converted
without custom ROS messages.

## Record episodes

In another terminal:

```bash
cd /home/ww/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 run franka_data_collection episode_bag_recorder \
  --task "pick up the block" \
  --output-dir datasets/rosbags \
  --storage sqlite3 \
  --topics /teleop/action_json /joint_states /camera/image_raw /tf /tf_static /servo_node/status
```

Keys:

```text
r  start recording a new episode
s  stop current episode and mark success
f  stop current episode and mark failure
q  quit
```

## Generate OpenVLA conversion manifest

```bash
python3 converters/rosbag_manifest_to_openvla_manifest.py \
  --episodes-jsonl datasets/rosbags/episodes.jsonl \
  --output datasets/openvla_manifest.json
```

This produces a stable manifest for the next converter step. The next step is a
ROS-aware converter that reads each bag, aligns `/teleop/action_json`,
`/joint_states`, and camera frames by timestamp, then writes RLDS/OpenVLA
training examples.

## Real robot boundary

Do not command the real Franka directly from the keyboard process. The intended
hardware path is:

```text
keyboard_joint_teleop
  -> MoveIt Servo
  -> ros2_control
  -> franka_ros2
  -> Franka robot
```

Keep `safe_controls` as a separate low-speed validation and emergency debugging
tool.
