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
  --prompt "pick up the block"
```

The script sends camera pixels plus zero joint/gripper placeholders and prints the returned action shape. It intentionally does not execute actions.

On the current local machine, `/dev/video4` is the usable external RGB view of the table and Franka. `/dev/video0` is the laptop webcam, `/dev/video2` is a grayscale/internal stream, and `/dev/video6` is not directly usable as RGB through OpenCV.

The first real policy call can take long enough to trigger websocket keepalive timeouts while JAX compiles. The dry-run script disables websocket pings for this client process so a slow first inference can finish.
