# Franka Safe Controls

This directory contains small, conservative Franka FCI programs that start from the robot's current state.

Build:

```bash
cmake -S safe_controls -B safe_controls/build \
  -DCMAKE_PREFIX_PATH=/home/ww/.local/lib/python3.10/site-packages/cmeel.prefix
cmake --build safe_controls/build --parallel 4
```

Programs:

- `read_state_once`: read one robot state frame.
- `hold_current_position`: enter joint-position control and hold the current joint target for a short time.
- `tiny_joint_velocity`: move one joint with a very small cosine velocity profile, then stop.
- `tiny_joint_position`: move one joint to a very small relative target using a smooth position profile.
- `tiny_joint_velocity_vector`: execute one very small 7-joint velocity vector for 0.1-1.0 s, then stop.

Run only after Desk is ready, FCI is active, the workspace is clear, and the emergency stop is reachable.
The motion programs require typing `YES` before control starts.

Example 7-joint vector command:

```bash
safe_controls/build/tiny_joint_velocity_vector \
  192.168.0.110 \
  0.001 0 0 0 0 0 0 \
  0.2
```
