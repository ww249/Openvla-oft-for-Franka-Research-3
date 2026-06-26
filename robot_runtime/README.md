# Franka OpenPI Robot Runtime

This folder contains the local, robot-side runtime pieces for the OpenPI route.

Current scope:

- Probe local V4L2 cameras.
- Capture one RGB frame from an external camera.
- Build a DROID-style OpenPI observation.
- Optionally query a remote OpenPI policy server.

These scripts do not command the Franka arm.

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
