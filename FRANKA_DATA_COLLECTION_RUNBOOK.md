# Franka 数据采集操作手册

这套流程使用 `safe_controls` 直接控制真实机械臂，ROS2 只负责发布相机、桥接状态/动作、录制 rosbag。


guvcview -d /dev/video4
事实查看相机画面

## 开始前检查

确认以下条件满足：

- Franka Desk 已经 Ready，并且 FCI 已激活。
- 机械臂工作空间内没有障碍物。
- 急停按钮在手边，随时可按。
- 外置 RGB 相机是 `/dev/video4`。

如果之前开过相机节点，先关掉旧进程，避免占用 `/dev/video4`：

```bash
pkill -f "opencv_camera_publisher" || true
```

可选的快速检查：

```bash
cd ~/Codes/Franka
safe_controls/build/read_state_once 192.168.0.110
python3 robot_runtime/camera_probe.py --devices 4 --width 1280 --height 720 --warmup 2 --save-dir captures_probe_external
```

## 终端 1：启动相机

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

ros2 run franka_data_collection opencv_camera_publisher \
  --camera 4 \
  --width 1280 \
  --height 720 \
  --fps 15 \
  --encoding rgb8
```

如果需要检查相机帧率，在另一个终端运行：

```bash
source /opt/ros/humble/setup.bash
ros2 topic hz /camera/image_raw
```

期望帧率约为 `15 Hz`。

## 终端 2：启动状态桥接

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
mkdir -p datasets/live

ros2 run franka_data_collection state_jsonl_bridge \
  --state-jsonl datasets/live/franka_fci_state.jsonl
```

这个节点会发布：

```text
/joint_states
/teleop/action_json
/franka/robot_state_json
/franka/gripper_state_json
```

## 终端 3：启动 episode 录制器

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

ros2 run franka_data_collection episode_bag_recorder \
  --task "pick up the block" \
  --output-dir datasets/rosbags \
  --topics \
  /camera/image_raw \
  /joint_states \
  /teleop/action_json \
  /franka/robot_state_json \
  /franka/gripper_state_json
```

录制器按键：

```text
z  开始录制一条新的 episode
x  停止当前 episode，并标记为成功
c  停止当前 episode，并标记为失败
v  退出录制器
```

## 终端 4：启动机械臂控制

使用下面这个命令可以读取真实键盘按下/松开事件，控制更稳定：
如果夹爪g o有问题，按h，恢复夹爪状态
```bash
cd ~/Codes/Franka
mkdir -p datasets/live

sudo safe_controls/build/keyboard_cartesian_velocity \
  192.168.0.110 \
  0.045 \
  120 \
  0.0 \
  /dev/input/by-path/platform-i8042-serio-0-event-kbd \
  datasets/live/franka_fci_state.jsonl
```

控制程序现在不会要求输入 `Y`，启动后会直接进入键盘控制。启动前必须先确认工作空间安全、急停可触达。

机械臂控制按键：

```text
w/s    -X / +X
a/d    -Y / +Y
r/f    +Z / -Z
j/l    绕夹爪自身 tool Z 轴旋转
[/]    夹爪关一点 / 开一点
h      夹爪 homing；当 max_width 为 0 或无效时先按这个
g      抓取并保持
o      完全打开夹爪
t      安全上抬 5 cm
p      停止当前控制，重置到默认位姿，然后继续键盘控制
space  停止笛卡尔运动
q      打开夹爪并退出
```

当前夹爪旋转速度是 `0.20 rad/s`。夹住物体后，末端平移和旋转速度不会再自动变慢。

## 每条数据前：重置到默认位姿

默认 reset 位姿已经保存到：

```text
safe_controls/config/franka_reset_default_q.txt
```

当前默认关节角是：

```text
[1.211700, 0.008641, 0.030189, -2.443350, -0.074370, 2.427040, 2.160040]
```

执行 reset 有两种方式。

方式 1：在机械臂控制程序里按 `p`。程序会先平滑停止当前笛卡尔控制，然后重置到默认位姿，重置完成后自动继续键盘控制，不需要重新启动终端 4。

方式 2：单独运行 reset 程序。此时必须先退出终端 4 的键盘控制程序，确保没有其它 FCI 控制循环在运行。然后运行：

```bash
cd ~/Codes/Franka

safe_controls/build/reset_to_default_pose \
  192.168.0.110 \
  safe_controls/config/franka_reset_default_q.txt
```

程序会显示当前状态、目标关节角、最大关节变化量和预计运动时间。确认安全后输入 `Y`。

如果以后要把新的当前姿态设置为默认 reset 位姿，先把机械臂手动移动到目标姿态，然后运行：

```bash
cd ~/Codes/Franka

safe_controls/build/read_state_once 192.168.0.110
```

把输出里的 `q: [...]` 七个数写入：

```text
safe_controls/config/franka_reset_default_q.txt
```

文件里只需要七个数字，用空格分隔。

## 正常采集流程

1. 打开终端 1，启动相机。
2. 打开终端 2，启动状态桥接。
3. 打开终端 3，启动录制器。
4. 每条 episode 开始前，如果机械臂不在默认位姿，先运行 `reset_to_default_pose`，或者在上一次控制程序里按 `p` 重置。
5. 打开终端 4，启动机械臂控制。
6. 在终端 3 按 `z` 开始录制。
7. 在终端 4 控制机械臂完成任务。
8. 回到终端 3，按 `x` 标记成功，或按 `c` 标记失败。
9. 在终端 4 按 `p` 重置到默认位姿并继续控制，或者按 `q` 退出键盘控制。
10. 如果要继续采下一条 episode，确认机械臂已回到默认位姿，然后重复第 5 步开始。

## 检查最新录制结果

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash

latest="$(ls -td datasets/rosbags/20* | head -1)"
echo "$latest"
ros2 bag info "$latest"
tail -1 datasets/rosbags/episodes.jsonl
```

一条完整的 bag 应该包含这些 topic：

```text
/camera/image_raw
/joint_states
/teleop/action_json
/franka/robot_state_json
/franka/gripper_state_json
```

## 常见问题

如果相机报错，提示打不开 `/dev/video4`，通常是旧进程占用了相机：

```bash
fuser -v /dev/video4
pkill -f "opencv_camera_publisher" || true
```

如果录制器提示非法 topic，例如 `/franka/`，说明命令换行时把 topic 断开了。正确 topic 必须完整写成：

```text
/franka/robot_state_json
```

不能写成：

```text
/franka/
robot_state_json
```

如果缺少 `/joint_states`，确认终端 4 的机械臂控制命令最后带了这个 JSONL 路径：

```text
datasets/live/franka_fci_state.jsonl
```

如果夹爪显示 `max_width: 0`，或者按 `g` 提示 `gripper max_width is invalid`，说明 Franka Hand 需要 homing。可以在控制程序里按 `h`，或者单独运行：

```bash
cd ~/Codes/Franka
safe_controls/build/gripper_homing 192.168.0.110
```
