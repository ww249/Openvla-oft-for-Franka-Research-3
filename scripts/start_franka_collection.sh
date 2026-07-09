#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="${ROOT_DIR:-$HOME/Codes/Franka}"
ROBOT_HOST="${ROBOT_HOST:-192.168.0.110}"
TASK="${TASK:-pick up the banana and place it into the plate}"
CAMERA_INDEX="${CAMERA_INDEX:-4}"
CAMERA_WIDTH="${CAMERA_WIDTH:-1280}"
CAMERA_HEIGHT="${CAMERA_HEIGHT:-720}"
CAMERA_FPS="${CAMERA_FPS:-30}"
LINEAR_SPEED="${LINEAR_SPEED:-0.045}"
WATCHDOG_MS="${WATCHDOG_MS:-120}"
PAYLOAD_MASS="${PAYLOAD_MASS:-0.0}"
INPUT_DEVICE="${INPUT_DEVICE:-/dev/input/by-path/platform-i8042-serio-0-event-kbd}"
STATE_JSONL="${STATE_JSONL:-datasets/live/franka_fci_state.jsonl}"
OUTPUT_DIR="${OUTPUT_DIR:-datasets/rosbags}"
SESSION_PREFIX="${SESSION_PREFIX:-franka_collect}"

if [[ ! -d "$ROOT_DIR" ]]; then
  echo "Project directory not found: $ROOT_DIR" >&2
  exit 1
fi

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ROS2 Humble setup not found: /opt/ros/humble/setup.bash" >&2
  exit 1
fi

if ! command -v gnome-terminal >/dev/null 2>&1; then
  echo "gnome-terminal is required for this one-command launcher." >&2
  exit 1
fi

if [[ ! -e "/dev/video${CAMERA_INDEX}" ]]; then
  echo "Camera /dev/video${CAMERA_INDEX} not found." >&2
  echo "Set CAMERA_INDEX, for example: CAMERA_INDEX=0 $0" >&2
  exit 1
fi

mkdir -p "$ROOT_DIR/datasets/live" "$ROOT_DIR/$OUTPUT_DIR"

echo
echo "Franka data collection launcher"
echo
echo "It will open 4 terminal windows:"
echo "  1. camera    -> /camera/image_raw + /camera/camera_info at ${CAMERA_WIDTH}x${CAMERA_HEIGHT} ${CAMERA_FPS} Hz"
echo "  2. bridge    -> 7D action, 15D proprio, state, gripper ROS2 topics"
echo "  3. recorder  -> press z/x/c/v here to record episodes"
echo "  4. control   -> use keyboard to move the robot"
echo
echo "Recorder keys:"
echo "  z  start episode"
echo "  x  stop and mark success"
echo "  c  stop and mark failure"
echo "  v  quit recorder"
echo
echo "Robot control keys:"
echo "  w/s  -X/+X      a/d  -Y/+Y      r/f  +Z/-Z"
echo "  j/l  rotate gripper around its own tool Z axis"
echo "  h    home gripper"
echo "  [/]  close/open gripper step"
echo "  g    grasp      o    open       t    safe lift       p reset"
echo "  space stop      q    open gripper and quit"
echo
echo "Before using the control window, confirm:"
echo "  - Franka Desk is Ready and FCI is active"
echo "  - workspace is clear"
echo "  - emergency stop is reachable"
echo
echo "Task: $TASK"
echo "Robot: $ROBOT_HOST"
echo "Camera: /dev/video${CAMERA_INDEX}"
echo

if pgrep -f "opencv_camera_publisher|state_jsonl_bridge|episode_bag_recorder|keyboard_cartesian_velocity" >/dev/null; then
  echo "Existing Franka collection/control processes were detected."
  echo "Starting duplicates can make the camera fail or record mixed data."
  read -r -p "Stop existing camera/bridge/recorder/control processes now? [y/N] " STOP_EXISTING
  if [[ "$STOP_EXISTING" =~ ^[Yy]$ ]]; then
    pkill -f "opencv_camera_publisher" || true
    pkill -f "state_jsonl_bridge" || true
    pkill -f "episode_bag_recorder" || true
    pkill -f "keyboard_cartesian_velocity" || true
    sleep 1
    echo "Existing processes stopped."
  else
    echo "Keeping existing processes. If the camera tab fails, close old camera tabs and rerun."
  fi
  echo
fi

read -r -p "Press Enter to open the 4 windows, or Ctrl-C to cancel. "

COMMON="cd '$ROOT_DIR'; source /opt/ros/humble/setup.bash; source ros2_ws/install/setup.bash"

CAMERA_CMD="$COMMON; ros2 run franka_data_collection opencv_camera_publisher --camera '$CAMERA_INDEX' --width '$CAMERA_WIDTH' --height '$CAMERA_HEIGHT' --fps '$CAMERA_FPS' --encoding rgb8"

BRIDGE_CMD="$COMMON; mkdir -p datasets/live; ros2 run franka_data_collection state_jsonl_bridge --state-jsonl '$STATE_JSONL' --publish-rate-hz 100 --action-rate-hz 10"

RECORDER_CMD="$COMMON; ros2 run franka_data_collection episode_bag_recorder --task '$TASK' --output-dir '$OUTPUT_DIR' --camera-fps '$CAMERA_FPS' --control-rate-hz 100 --action-rate-hz 10 --topics /camera/image_raw /camera/camera_info /joint_states /teleop/action_json /franka/ee_pose_json /franka/robot_state_json /franka/gripper_state_json /franka/proprio_json"

CONTROL_CMD="cd '$ROOT_DIR'; mkdir -p datasets/live; sudo safe_controls/build/keyboard_cartesian_velocity '$ROBOT_HOST' '$LINEAR_SPEED' '$WATCHDOG_MS' '$PAYLOAD_MASS' '$INPUT_DEVICE' '$STATE_JSONL'"

launch_terminal() {
  local title="$1"
  local command="$2"
  gnome-terminal --title="$title" -- bash -lc "$command; exec bash" &
}

launch_terminal "${SESSION_PREFIX}: camera" "$CAMERA_CMD"
sleep 0.3
launch_terminal "${SESSION_PREFIX}: bridge" "$BRIDGE_CMD"
sleep 0.3
launch_terminal "${SESSION_PREFIX}: recorder" "$RECORDER_CMD"
sleep 0.3
launch_terminal "${SESSION_PREFIX}: control" "$CONTROL_CMD"

echo
echo "Launched. Use the recorder window for z/x/c/v and the control window for robot motion."
