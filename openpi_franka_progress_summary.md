# OpenPI Franka 实机联调进展总结

日期：2026-06-26

## 当前结论

已经实现并实机验证了这条链路：

```text
本地外部相机 /dev/video4
+ Franka 当前关节角 q
-> 本地 openpi-client
-> SSH 隧道到 AutoDL
-> AutoDL pi05_droid policy server
-> 返回 DROID action chunk
-> 本地解析、限幅
-> C++ safe_controls 安全执行器
-> Franka 执行极小关节速度动作
```

目前属于 **OpenPI 推理 + Franka 极小安全动作验证**，还不是完整自主抓取系统。

## 已完成事项

### 1. AutoDL OpenPI policy server

- 在 AutoDL 上完成 OpenPI 环境部署。
- 使用 Python 3.11 conda 环境运行 OpenPI。
- 跑通 `pi05_droid` checkpoint。
- 通过 SSH tunnel 让本地访问 AutoDL 上的 policy server：

```bash
ssh -N -L 8000:127.0.0.1:8000 root@connect.westc.seetacloud.com -p 30267
```

- 本地访问地址为：

```text
127.0.0.1:8000
```

### 2. 本地相机验证

已探测本机 V4L2 相机：

| 设备 | 结果 | 判断 |
|---|---|---|
| `/dev/video0` | 640x480 RGB | 内置摄像头，不作为主视角 |
| `/dev/video2` | 640x360 灰度 | 不作为 OpenPI RGB 主视角 |
| `/dev/video4` | 1280x720 RGB | 当前推荐外部相机 |
| `/dev/video6` | 1024x512 特殊/深度流 | OpenCV 下不直接作为 RGB 输入 |

当前 OpenPI 观测使用：

```text
observation/exterior_image_1_left <- /dev/video4
observation/wrist_image_left      <- 暂时复制 /dev/video4
```

注意：Franka 本体没有 wrist camera。现在复制外部相机只是为了跑通 DROID checkpoint 的输入格式，策略效果不能按完整 DROID 硬件预期理解。

### 3. Franka 只读状态接入

已通过 `safe_controls/build/read_state_once` 读取 Franka FCI 状态：

```bash
safe_controls/build/read_state_once 192.168.0.110
```

Python 侧封装为：

```text
robot_runtime/franka_state.py
```

已验证 FCI 开启后可以读到：

```text
robot_mode="Idle"
q=[7维关节角]
current_errors=[]
last_motion_errors=[]
```

### 4. OpenPI dry-run 客户端

主要脚本：

```text
robot_runtime/openpi_droid_dry_run.py
```

支持：

- 读取 `/dev/video4`。
- 可选读取 Franka 当前 `q`。
- 构造 DROID observation。
- 调用 AutoDL policy server。
- 打印 action 统计。
- 保存 JSON。
- 不控制 Franka。

示例：

```bash
python3 robot_runtime/openpi_droid_dry_run.py \
  --camera 4 \
  --host 127.0.0.1 \
  --port 8000 \
  --robot-host 192.168.0.110 \
  --prompt "pick up the banana" \
  --save-json dryrun_logs/openpi_droid_with_franka_state.json
```

已验证返回：

```text
actions.shape=(15, 8)
```

DROID action 解释：

```text
action[:, :7] = DROID joint velocity 风格动作
action[:, 7]  = gripper signal
```

### 5. 动作安全解析

新增：

```text
robot_runtime/action_safety.py
```

功能：

- 校验 action chunk 形状。
- 拆分 7 维关节速度和 1 维夹爪信号。
- 统计 raw action min/max/mean。
- 统计 joint velocity absmax。
- 夹爪按阈值二值化。
- 生成限幅后的安全预览。

dry-run 默认安全预览限幅：

```text
0.03 rad/s
```

实际 guarded execution 默认更保守：

```text
0.005 rad/s
```

### 6. C++ 安全执行器

已有安全控制程序：

```text
safe_controls/read_state_once
safe_controls/hold_current_position
safe_controls/tiny_joint_velocity
safe_controls/tiny_joint_position
```

新增 7 维速度向量执行器：

```text
safe_controls/tiny_joint_velocity_vector
```

源码：

```text
safe_controls/src/tiny_joint_velocity_vector.cpp
```

硬限制：

```text
每关节速度绝对值 <= 0.01 rad/s
持续时间 0.1 到 1.0 s
最大隐含位移 <= 0.005 rad
```

执行前仍然要求 C++ 端手动确认：

```text
Type Y to continue:
```

### 7. OpenPI 第一帧 action 安全执行

新增：

```text
robot_runtime/openpi_guarded_first_action.py
```

流程：

```text
读取 Franka q
读取相机
调用 OpenPI
取 action[0, :7]
限幅到 0.005 rad/s
打印 C++ executor command
可选 --execute 执行
```

preview 示例：

```bash
python3 robot_runtime/openpi_guarded_first_action.py \
  --camera 4 \
  --host 127.0.0.1 \
  --port 8000 \
  --robot-host 192.168.0.110 \
  --prompt "pick up the banana"
```

实际执行必须加：

```bash
--execute
```

并且仍然需要 C++ 端输入 `Y`。

已完成一次单步实机执行，执行后：

```text
robot_mode: "Idle"
current_errors: []
last_motion_errors: []
```

### 8. 手动确认的短闭环

新增：

```text
robot_runtime/openpi_guarded_step_loop.py
```

流程：

```text
for step in steps:
  读取 Franka q_before
  读取相机
  OpenPI 推理
  取第一帧 action
  限幅到 0.005 rad/s
  调用 C++ 安全执行器
  人工输入 Y 后执行 0.2s
  读取 q_after
  保存日志
```

运行命令：

```bash
python3 robot_runtime/openpi_guarded_step_loop.py \
  --camera 4 \
  --host 127.0.0.1 \
  --port 8000 \
  --robot-host 192.168.0.110 \
  --prompt "pick up the banana" \
  --steps 3 \
  --log-json dryrun_logs/openpi_guarded_step_loop.json
```

已完成 3 步实机 guarded loop：

```text
step 1 returncode=0
step 2 returncode=0
step 3 returncode=0
```

最终状态：

```text
robot_mode: "Idle"
current_errors: []
last_motion_errors: []
```

日志：

```text
dryrun_logs/openpi_guarded_step_loop.json
```

## 当前仓库关键文件

```text
openpi_franka_autodl.md
openpi_franka_progress_summary.md

robot_runtime/
  README.md
  camera_probe.py
  action_safety.py
  franka_state.py
  openpi_droid_dry_run.py
  openpi_guarded_first_action.py
  openpi_guarded_step_loop.py

safe_controls/
  README.md
  CMakeLists.txt
  include/safe_controls/safety.h
  src/read_state_once.cpp
  src/hold_current_position.cpp
  src/tiny_joint_velocity.cpp
  src/tiny_joint_position.cpp
  src/tiny_joint_velocity_vector.cpp

scripts/
  autodl_openpi_bootstrap.sh
  openpi_droid_random_client.py
```

## 已提交记录

```text
1c0a9c8 Add guarded OpenPI step loop
9dcb38b Add guarded OpenPI first action bridge
5d23f3a Add optional Franka state dry run input
96e9d1d Add DROID action safety preview
df15352 Document OpenPI policy dry run
591a023 Add OpenPI Franka dry-run runtime
23217f1 Add initial Franka safe controls
```

## 当前限制和风险

### Wrist image

Franka 本体没有 wrist camera。当前做法是：

```text
wrist_image_left = exterior_image_1_left.copy()
```

这只是格式兼容，不是完整 DROID 观测。后续如果要提高策略效果，应安装腕部相机或重新适配/微调模型。

### Gripper

当前已经解析 OpenPI 第 8 维 gripper signal，但没有控制夹爪。

Franka Hand 状态和控制不在 `franka::RobotState` 里，需要单独使用：

```cpp
franka::Gripper gripper(hostname);
auto state = gripper.readOnce();
gripper.move(width, speed);
gripper.grasp(width, speed, force);
```

下一步应先做：

```text
safe_controls/read_gripper_once.cpp
safe_controls/tiny_gripper_move.cpp
```

先只读夹爪状态，再做很慢、小范围开合测试。不要直接把 OpenPI gripper action 接到真实夹爪。

### Action mapping

`pi05_droid` 是 DROID 分布，动作含义更接近 DROID joint velocity + gripper convention。当前只做极小速度限幅验证，不代表已经完成稳定可用的任务执行。

### 自动闭环

当前短闭环每步都人工确认。还没有启用自动连续执行。自动连续执行前至少需要：

- 腕部相机或更可靠的单相机适配。
- 真实夹爪状态和控制。
- 更完整的日志和异常停止策略。
- 明确任务空间、安全边界和急停流程。

## 建议下一步

1. 增加 Franka Hand 只读状态工具。
2. 增加 Franka Hand 极小开合测试工具。
3. 确认是否安装 wrist camera。
4. 继续用 `openpi_guarded_step_loop.py` 做少量人工确认测试，但不要扩大速度。
5. 如果要做抓取任务，先固定场景、固定物体、固定 prompt，收集多次 JSON 日志后再判断动作趋势。
