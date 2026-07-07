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
- `keyboard_joint_pulse`: interactively hold keys to command joint velocity, with a no-key watchdog stop.
- `keyboard_cartesian_velocity`: interactively hold keys to command end-effector Cartesian velocity.
- `tiny_joint_velocity_vector`: execute one very small 7-joint velocity vector for 0.1-1.0 s, then stop.
- `read_gripper_once`: read one Franka Hand state frame.
- `tiny_gripper_move`: move the Franka Hand by a very small relative width delta.

Run only after Desk is ready, FCI is active, the workspace is clear, and the emergency stop is reachable.
The motion programs require typing `YES` before control starts.

Example 7-joint vector command:

```bash
safe_controls/build/tiny_joint_velocity_vector \
  192.168.0.110 \
  0.001 0 0 0 0 0 0 \
  0.2
```

Interactive FCI keyboard hold-to-move control:

```bash
safe_controls/build/keyboard_joint_pulse 192.168.0.110
```

Optional velocity and no-key watchdog:

```bash
safe_controls/build/keyboard_joint_pulse 192.168.0.110 0.03 120
```

Keys:

```text
1..7   select joint
j/l    hold negative/positive velocity on selected joint
q      quit
```

The default velocity is 0.03 rad/s. If no repeated `j` or `l` key arrives within
120 ms, the command returns to zero. This depends on OS keyboard repeat.

Interactive FCI Cartesian hold-to-move control:

```bash
safe_controls/build/keyboard_cartesian_velocity 192.168.0.110
```

Optional linear velocity and no-key watchdog:

```bash
safe_controls/build/keyboard_cartesian_velocity 192.168.0.110 0.06 120
```

Optional payload mass compensation:

```bash
safe_controls/build/keyboard_cartesian_velocity 192.168.0.110 0.06 120 0.2
```

For true key press/release handling and reliable multi-axis hold-to-move, the
tool now uses the Linux evdev keyboard input path by default:

```bash
sudo safe_controls/build/keyboard_cartesian_velocity 192.168.0.110 0.06 120 0.2
```

The default input device is `/dev/input/by-path/platform-i8042-serio-0-event-kbd`
on this machine. Without evdev permissions the tool falls back to terminal input,
where normal key release events are not available. Pass `none` as the fifth
argument only to force terminal fallback:

```bash
safe_controls/build/keyboard_cartesian_velocity 192.168.0.110 0.06 120 0.2 none
```

Keys command translation in the Franka base/world frame:

```text
w/s    -X / +X
a/d    -Y / +Y
r/f    +Z up / -Z down
j/l    rotate gripper around its own tool Z axis
[/]    close / open gripper by one small step
h      home gripper if max_width is invalid
g      grasp object and hold
o      fully open gripper
t      safe lift +Z by 5 cm
p      stop Cartesian control, reset to default joint pose, then continue
m      toggle latched multi-axis mode
space  stop translation in latched mode
q      open gripper, then quit
```

The default linear velocity is 0.06 m/s. The default gripper roll velocity is
0.20 rad/s around the current end-effector tool Z axis.
Multiple translation keys can be held together for diagonal motion, such as
`w+d` for combined X/Y movement. The combined vector is normalized so diagonal
motion does not exceed the configured linear velocity.
In evdev mode, multiple translation keys can be held together directly and
releasing all `w/a/s/d/r/f/j/l` keys stops motion. Because a normal terminal may only
repeat the last held key, use latched multi-axis/roll mode only in terminal fallback:
press `m`, press `w` then `d`, and the robot keeps moving diagonally until
`space` is pressed.
After a successful `g`, manual Cartesian velocity stays the same as before grasping.
The gripper step is 5 mm at 0.04 m/s. Gripper commands are relative width moves;
only one gripper command runs at a time.
`g` runs a Franka Hand `grasp` command toward 0 mm at 30 N, then applies this
project rule: final width > 10 mm means grasped and the gripper keeps holding;
final width <= 10 mm means nothing was grasped, so the gripper opens to
`max_width`. A successful `g` automatically starts a 5 cm safe lift. `o` opens
the gripper to `max_width`.
During the safe lift, manual translation keys are ignored. After reaching the
5 cm target, the tool commands zero velocity and waits 0.35 s at rest before
accepting manual translation again.
If any joint is within 0.08 rad of a configured joint limit, the safe lift is
refused and the tool prints the limiting joint. Move away from that configuration
manually before trying `t` or `g` auto-lift again.
If a Cartesian control error occurs, the tool prints the robot state and attempts
`automaticErrorRecovery()`.
On normal `q` exit, the tool first opens the gripper to `max_width`, then prints
the final robot and gripper state. Cartesian velocity is ramped to zero before
`MotionFinished` is returned, so quitting during latched motion does not command
an abrupt stop.

Read the Franka Hand:

```bash
safe_controls/build/read_gripper_once 192.168.0.110
```

Home the Franka Hand if `max_width` is zero or invalid:

```bash
safe_controls/build/gripper_homing 192.168.0.110
```

Run a tiny Franka Hand move. Positive delta opens, negative delta closes. The program clamps
the target to the hardware width range, limits absolute delta to 10 mm, limits speed to
0.02 m/s, and requires typing `Y`.

```bash
safe_controls/build/tiny_gripper_move 192.168.0.110 -0.002 0.01
safe_controls/build/tiny_gripper_move 192.168.0.110 0.002 0.01
```
