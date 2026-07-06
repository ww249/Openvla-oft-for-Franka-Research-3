# Franka 控制与数据采集当前状态总结

## 当前结论

当前仓库已经形成一条可用的真实机械臂控制与数据采集链路：

- 真实机械臂运动由 `safe_controls` 通过 `libfranka`/FCI 直接控制。
- ROS2 负责相机发布、状态/动作桥接和 rosbag episode 录制。
- 外置 RGB 相机使用 `/dev/video4`，已验证 `1280x720` 下可稳定发布约 `15 Hz`。
- 键盘控制支持平移、夹爪开合、抓取、安全上抬、夹爪绕 tool Z 轴旋转，以及按键 reset。
- episode 录制器已经过滤 `ros2 bag record` 冗长日志，并在停止录制后输出摘要。

## 主要命令

相机：

```bash
ros2 run franka_data_collection opencv_camera_publisher \
  --camera 4 \
  --width 1280 \
  --height 720 \
  --fps 15 \
  --encoding rgb8
```

状态桥接：

```bash
ros2 run franka_data_collection state_jsonl_bridge \
  --state-jsonl datasets/live/franka_fci_state.jsonl
```

录制器：

```bash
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

机械臂控制：

```bash
sudo safe_controls/build/keyboard_cartesian_velocity \
  192.168.0.110 \
  0.045 \
  120 \
  0.0 \
  /dev/input/by-path/platform-i8042-serio-0-event-kbd \
  datasets/live/franka_fci_state.jsonl
```

完整中文操作手册见：

```text
FRANKA_DATA_COLLECTION_RUNBOOK.md
```

## 控制功能

`keyboard_cartesian_velocity` 当前能力：

- `w/s`: X 方向移动
- `a/d`: Y 方向移动
- `r/f`: Z 方向移动
- `j/l`: 绕夹爪自身 tool Z 轴旋转
- `[/]`: 夹爪关一点 / 开一点
- `g`: 抓取并保持，成功后自动安全上抬
- `o`: 完全打开夹爪
- `t`: 安全上抬 5 cm
- `p`: 停止当前笛卡尔控制，reset 到默认位姿，然后继续键盘控制
- `space`: 停止笛卡尔运动
- `q`: 打开夹爪并退出

当前速度参数：

```text
线速度: 0.045 m/s
夹爪旋转速度: 0.28 rad/s
线加速度限制: 0.35 m/s^2
角加速度限制: 0.7 rad/s^2
```

启动键盘控制时不再要求输入 `Y`。这提高了采集效率，但操作前仍必须人工确认工作空间和急停。

## Reset 功能

默认 reset 位姿文件：

```text
safe_controls/config/franka_reset_default_q.txt
```

当前默认关节角：

```text
1.211700 0.008641 0.030189 -2.443350 -0.074370 2.427040 2.160040
```

reset 参数：

```text
最大关节差限制: 2.5 rad
reset 最大关节速度: 0.22 rad/s
reset 最短时间: 3 s
```

也保留了单独 reset 程序：

```bash
safe_controls/build/reset_to_default_pose \
  192.168.0.110 \
  safe_controls/config/franka_reset_default_q.txt
```

## 数据采集反馈优化

`episode_bag_recorder` 现在会：

- 按 `z` 开始录制前检查 requested topics 是否已存在。
- 隐藏 `ros2 bag record` 的底层刷屏日志。
- 按 `x` 或 `c` 停止后打印录制摘要。
- 在 `episodes.jsonl` 中保存 `summary` 字段。

摘要包括：

- 时长
- bag 大小
- 总消息数
- 每个 topic 的消息数和平均 Hz
- 缺 topic、相机帧率过低、录制时间过长等 warning

## 最近数据检查

最新成功 episode：

```text
datasets/rosbags/20260706_182704_pick_up_the_block
```

检查结果：

```text
success=true
时长: 110.0 s
大小: 4.3 GiB
总消息数: 18370
/camera/image_raw: 1651 条, 15.0 Hz
/joint_states: 4180 条, 38.0 Hz
/teleop/action_json: 4179 条, 38.0 Hz
/franka/robot_state_json: 4180 条, 38.0 Hz
/franka/gripper_state_json: 4180 条, 38.0 Hz
非零动作: 1668
```

第二新 episode：

```text
datasets/rosbags/20260706_165431_pick_up_the_block
```

该条 `success=false`，时长约 36 分钟，大小约 `85.6 GiB`，不建议作为有效训练数据使用，倾向于调试或忘记停止录制导致。
