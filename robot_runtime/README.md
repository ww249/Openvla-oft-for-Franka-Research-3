# Franka Robot Runtime

This folder contains the local, robot-side runtime pieces for policy deployment.

Current scope:

- Probe local V4L2 cameras.
- Capture one RGB frame from an external camera.
- Build a DROID-style OpenPI observation.
- Optionally query a remote OpenPI policy server.
- Query an OpenVLA-OFT policy server and post-process Franka 7D action chunks.
- Stream safe Cartesian velocity commands to libfranka through `safe_controls`.

OpenVLA runtime defaults to dry-run. It does not command the Franka arm unless
`--execute` and `--executor-cmd` are both provided.

## Camera Probe

```bash
python3 robot_runtime/camera_probe.py --save-dir captures
```

Useful options:

```bash
python3 robot_runtime/camera_probe.py --devices 0 2 4 6 --save-dir captures
python3 robot_runtime/camera_probe.py --width 640 --height 480 --warmup 15
```

The first valid saved image is a good candidate for the external camera input.

## Dry-Run OpenPI Client

Install the OpenPI client on the local robot machine:

```bash
cd /path/to/openpi/packages/openpi-client
pip install -e .
```

Start or tunnel the policy server so it is reachable at `127.0.0.1:8000`, then run:

```bash
python3 robot_runtime/openpi_droid_dry_run.py \
  --camera 4 \
  --prompt "pick up the block" \
  --no-policy
```

After installing `openpi-client`, query the policy server:

```bash
python3 robot_runtime/openpi_droid_dry_run.py \
  --camera 4 \
  --host 127.0.0.1 \
  --port 8000 \
  --prompt "pick up the block" \
  --save-json dryrun_logs/openpi_droid_last.json
```

The script sends camera pixels plus zero joint/gripper placeholders and prints the returned action shape, joint-velocity range, gripper range, and a severely clipped first-action preview. It intentionally does not execute actions.

For DROID checkpoints, OpenPI returns an action chunk shaped like `(H, 8)`. The first 7 values are DROID joint-velocity style commands, and the final value is the gripper signal. The dry-run client clips the preview to `--max-abs-joint-velocity 0.03` by default and binarizes the gripper with `--gripper-threshold 0.5`; this is only for inspection, not robot control.

To include real Franka joint positions in the observation while still doing no control:

```bash
python3 robot_runtime/openpi_droid_dry_run.py \
  --camera 4 \
  --host 127.0.0.1 \
  --port 8000 \
  --robot-host 192.168.0.110 \
  --prompt "pick up the block" \
  --save-json dryrun_logs/openpi_droid_with_franka_state.json
```

This calls `safe_controls/build/read_state_once` once and fails if the robot is unreachable or not ready. It never starts a Franka control loop.

## Guarded First Action

After the 7-joint vector executor is built, preview the first OpenPI action that would be sent to it:

```bash
python3 robot_runtime/openpi_guarded_first_action.py \
  --camera 4 \
  --host 127.0.0.1 \
  --port 8000 \
  --robot-host 192.168.0.110 \
  --prompt "pick up the block"
```

This clips the first policy action to `0.005 rad/s` by default and prints the exact `safe_controls/build/tiny_joint_velocity_vector` command. It does not move the robot unless `--execute` is added, and the C++ program still requires typing `Y`.

For a short manually confirmed loop, run:

```bash
python3 robot_runtime/openpi_guarded_step_loop.py \
  --camera 4 \
  --host 127.0.0.1 \
  --port 8000 \
  --robot-host 192.168.0.110 \
  --prompt "pick up the block" \
  --steps 3
```

Each step re-observes the camera and Franka state, asks the policy for a new action, clips the first action to `0.005 rad/s`, calls the C++ guarded executor, and records before/after state in `dryrun_logs/openpi_guarded_step_loop.json`.

On the current local machine, `/dev/video4` is the usable external RGB view of the table and Franka. `/dev/video0` is the laptop webcam, `/dev/video2` is a grayscale/internal stream, and `/dev/video6` is not directly usable as RGB through OpenCV.

The first real policy call can take long enough to trigger websocket keepalive timeouts while JAX compiles. The dry-run script disables websocket pings for this client process so a slow first inference can finish.

## OpenVLA-OFT Franka Runtime

OpenVLA-OFT deployment uses one third-person RGB image, 15D proprio, language
instruction, and returns a Franka action chunk shaped `16 x 7`:

```text
[dx, dy, dz, drx, dry, drz, gripper_action]
```

The action frame is Franka base / `fr3_link0`. The gripper convention matches
the data collection pipeline:

```text
 1.0  open
-1.0  close / grasp
 0.0  hold
```

The runtime follows the OpenVLA-OFT deploy recipe used during training:

- `center_crop=True`
- one RGB image input
- `use_proprio=True`
- `unnorm_key=franka3_banana_plate_all_success` by default
- language instruction: `pick up the banana and place it into the plate`
- model output action chunk length: `16`
- robot-side control rate: `10 Hz`

### Dry Run Without Robot

This verifies action parsing, chunk scheduling, deadband, clipping, gripper
thresholding, logging, and the runtime loop without camera or robot:

```bash
cd ~/Codes/Franka
python3 robot_runtime/openvla_franka_runtime.py \
  --mock-policy \
  --mock-camera \
  --mock-proprio \
  --steps 20 \
  --temporal-mode latest \
  --log-jsonl dryrun_logs/openvla_franka_runtime_latest.jsonl
```

Try temporal ensembling:

```bash
python3 robot_runtime/openvla_franka_runtime.py \
  --mock-policy \
  --mock-camera \
  --mock-proprio \
  --steps 20 \
  --temporal-mode temporal_ensemble \
  --ensemble-decay 0.6 \
  --log-jsonl dryrun_logs/openvla_franka_runtime_ensemble.jsonl
```

### Dry Run Against Server

The robot-side runtime expects an HTTP endpoint that accepts:

```json
{
  "image": "base64_jpeg",
  "state": [15 floats],
  "proprio": [15 floats],
  "instruction": "pick up the banana and place it into the plate",
  "prompt": "pick up the banana and place it into the plate",
  "unnorm_key": "franka3_banana_plate_all_success",
  "center_crop": true
}
```

The response may use any of these keys:

```json
{"actions": [[... 7 floats ...], "... 16 rows total ..."]}
```

Also accepted: `action`, `raw_action`, `action_chunk`, or nested `result`.

Run a dry server query with live camera and latest state JSONL:

```bash
cd ~/Codes/Franka
python3 robot_runtime/openvla_franka_runtime.py \
  --server-url http://127.0.0.1:8777/act \
  --camera 4 \
  --state-jsonl datasets/live/franka_fci_state.jsonl \
  --steps 20 \
  --temporal-mode latest \
  --log-jsonl dryrun_logs/openvla_franka_server_dryrun.jsonl
```

If the robot is not connected yet, keep `--mock-proprio`:

```bash
python3 robot_runtime/openvla_franka_runtime.py \
  --server-url http://127.0.0.1:8777/act \
  --camera 4 \
  --mock-proprio \
  --steps 5
```

### Action Post-Processing

Defaults are intentionally conservative:

```text
control_hz:          10
replan_steps:        4
translation deadband 0.0005 m per step
rotation deadband    0.002 rad per step
max delta xyz        0.012 m per step
max delta rot        0.060 rad per step
max velocity xyz     0.120 m/s
max velocity rot     0.450 rad/s
gripper deadband     0.15
open threshold       >= 0.5
close threshold      <= -0.5
```

Temporal modes:

```text
latest
  Re-query every replan_steps and execute the newest chunk's current action.
  This is the default for real-time robot feedback.

open_loop
  Re-query, then execute the first replan_steps from that chunk without mixing
  older predictions. This is simple and predictable.

temporal_ensemble
  Blend predictions from recent chunks that refer to the same current control
  step, with exponential decay toward newer chunks. Gripper uses the newest
  valid prediction because it is discrete and should not be half-open.
```

For the first real robot attempts, use `latest` or short `open_loop` with
`--replan-steps 2` or `--replan-steps 4`.

### Real Robot Execution

Build the stream executor:

```bash
cd ~/Codes/Franka
cmake -S safe_controls -B safe_controls/build
cmake --build safe_controls/build --target policy_cartesian_velocity_stream -j2
```

The executor reads lines from stdin:

```text
vx vy vz wx wy wz gripper_action
```

Use `--execute` only when Franka Desk is Ready, FCI is active, the workspace is
clear, and the emergency stop is reachable:

```bash
cd ~/Codes/Franka
mkdir -p datasets/live dryrun_logs
sudo -v

python3 robot_runtime/openvla_franka_runtime.py \
  --server-url http://127.0.0.1:8777/act \
  --camera 4 \
  --state-jsonl datasets/live/franka_fci_state.jsonl \
  --steps 200 \
  --temporal-mode latest \
  --replan-steps 2 \
  --execute \
  --executor-cmd "sudo -n safe_controls/build/policy_cartesian_velocity_stream 192.168.0.110 datasets/live/franka_openvla_state.jsonl 300" \
  --log-jsonl dryrun_logs/openvla_franka_execute.jsonl
```

The Python process converts OpenVLA deltas to 10Hz Cartesian velocity commands.
The C++ process applies a 300ms watchdog: if command streaming stalls, commanded
velocity decays to zero. It also logs Franka state JSONL compatible with the
existing ROS bridge.

## Interactive Franka VLA Deployment

For real robot trials, use the interactive launcher:

```bash
cd ~/Codes/Franka
export FRANKA_VLA_SSH_PASSWORD='your-server-password'

python3 robot_runtime/franka_vla_interactive.py
```

Current defaults:

```text
robot:        192.168.0.110
camera:       /dev/video4, 1280x720
task:         pick up the banana and place it into the plate
checkpoint:   easy50000
server:       ssh -p 23845 root@connect.weste.seetacloud.com
tunnel:       local 127.0.0.1:18777 -> server 127.0.0.1:8777
control:      10 Hz, open_loop, replan_steps=4
```

Menu:

```text
r  reset to the saved default joint pose
s  start VLA task
q  quit menu
```

During a VLA task, press `q` to stop immediately. The Python process sends zero
velocity commands and closes the C++ stream executor.

Recommended first real run:

```bash
cd ~/Codes/Franka
export FRANKA_VLA_SSH_PASSWORD='KCmoUOCHPYdC'
sudo -v

python3 robot_runtime/franka_vla_interactive.py \
  --remote-checkpoint easy50000 \
  --no-start-remote-server \
  --local-port 18778 \
  --max-velocity-trans 0.045 \
  --max-delta-trans 0.0045 \
  --record-root robot_runtime/test_runs/manual_cli
```

这组参数与采集/训练时的 10 Hz action delta 对齐：`0.0045 m/step * 10 Hz = 0.045 m/s`。`0.025 / 0.0025` 只能作为低速安全调试，会截断策略动作并改变轨迹长度。

If the server is already running and healthy, keep the default. If switching
models or recovering from a failed server process, add:

```bash
--restart-remote-server
```

To use the hard checkpoint selected by offline testing:

```bash
python3 robot_runtime/franka_vla_interactive.py \
  --remote-checkpoint hard80000 \
  --restart-remote-server
```

Dry-run against the real server without moving the robot:

```bash
python3 robot_runtime/franka_vla_interactive.py \
  --dry-run \
  --auto-start \
  --mock-camera \
  --mock-proprio \
  --max-steps 2 \
  --no-start-remote-server
```

### Web UI

The local web UI wraps the same interactive launcher, provides buttons for
`r/s/q`, and can record each test for replay:

```bash
cd ~/Codes/Franka
export FRANKA_VLA_SSH_PASSWORD='KCmoUOCHPYdC'
sudo -v

python3 robot_runtime/franka_vla_web_ui.py
```

Open:

```text
http://127.0.0.1:8088
```

Recorded runs are saved under:

```text
robot_runtime/test_runs/web_ui
```

Each run contains:

```text
frames/              camera and policy images
observations.jsonl   image/proprio rows at each policy request
chunks.jsonl         raw and processed 16x7 action chunks
steps.jsonl          executed per-step action and velocity commands
manifest.json        run parameters
```
