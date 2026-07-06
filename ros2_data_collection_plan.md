# ROS2 Franka Data Collection Plan

This project uses direct `libfranka` safety controls for real robot motion.
ROS2 is kept on the data side: camera publishing, optional action markers, joint
state topics from an external Franka/ROS driver if one is already running, and
episode rosbag recording.

## Current machine

- Ubuntu 22.04.5 LTS (`jammy`)
- Recommended ROS2 distribution: Humble
- `ros2` was not installed when this scaffold was created

## Workspace layout

```text
ros2_ws/src/franka_data_collection
  keyboard_joint_teleop      keyboard -> MoveIt Servo JointJog + JSON action
  opencv_camera_publisher    OpenCV camera -> /camera/image_raw
  state_jsonl_bridge         safe_controls JSONL -> ROS2 state/action topics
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
  python3-opencv \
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

## Start camera publisher

Use this when collecting image data. Change `--camera` to the actual `/dev/videoN`
index.

```bash
cd /home/ww/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 run franka_data_collection opencv_camera_publisher \
  --camera 4 \
  --width 1280 \
  --height 720 \
  --fps 15
```

Check that frames are publishing:

```bash
ros2 topic hz /camera/image_raw
```

## Bridge safe_controls data into ROS2

The real robot should still be driven by `safe_controls`. Give the controller a
JSONL output path, then bridge that file into ROS2 topics.

Terminal 1, start the bridge:

```bash
cd /home/ww/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
mkdir -p datasets/live
ros2 run franka_data_collection state_jsonl_bridge \
  --state-jsonl datasets/live/franka_fci_state.jsonl
```

Terminal 2, run the stable FCI keyboard controller with the same JSONL path:

```bash
cd /home/ww/Codes/Franka
mkdir -p datasets/live
safe_controls/build/keyboard_cartesian_velocity \
  192.168.0.110 \
  0.06 \
  120 \
  0.0 \
  default \
  datasets/live/franka_fci_state.jsonl
```

The bridge publishes:

```text
/joint_states                sensor_msgs/JointState
/teleop/action_json          std_msgs/String
/franka/robot_state_json     std_msgs/String
/franka/gripper_state_json   std_msgs/String
```

## Optional ROS action marker

This node publishes simple action JSON. It is useful for dataset labels, but it
is not required for direct `safe_controls` keyboard control.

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

In another terminal, record only the topics that actually exist in your current
run. For camera-only collection, omit `/joint_states` and `/teleop/action_json`.

```bash
cd /home/ww/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 run franka_data_collection episode_bag_recorder \
  --task "pick up the block" \
  --output-dir datasets/rosbags \
  --storage sqlite3 \
  --topics /camera/image_raw /joint_states /teleop/action_json /franka/robot_state_json /franka/gripper_state_json
```

Keys:

```text
z  start recording a new episode
x  stop current episode and mark success
c  stop current episode and mark failure
v  quit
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

Do not put real Franka motion control back inside this ROS2 package. Use the
known-good direct `safe_controls` binary for low-speed FCI keyboard control:

```bash
cmake -S safe_controls -B safe_controls/build
cmake --build safe_controls/build --parallel
safe_controls/build/keyboard_cartesian_velocity 192.168.0.110
```

ROS2 should collect data around that process, not own the control loop.
