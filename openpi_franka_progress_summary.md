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

## 2026-07-03 接续更新

已新增并编译通过 Franka Hand 工具：

```text
safe_controls/build/read_gripper_once
safe_controls/build/tiny_gripper_move
```

已完成只读实机检查：

```text
robot_mode: "Idle"
current_errors: []
last_motion_errors: []
gripper width: 0.0781204 m
gripper max_width: 0.07902 m
gripper is_grasped: false
```

已重新探测相机：

```text
/dev/video4: OK 1280x720 RGB
```

已新增并实机验证 FCI 直连键盘控制：

```text
safe_controls/build/keyboard_joint_pulse
```

当前版本是 hold-to-move：按住 `j/l` 时按当前选中关节输出速度，超过 watchdog
未收到重复按键后自动归零。默认：

```text
velocity: 0.03 rad/s
watchdog: 120 ms
```

初版极小脉冲测试内容：

```text
selected joint 1
l: positive pulse, 0.005 rad/s for 0.2 s
q_before[0]: 1.56631
q_after[0]: 1.56723
current_errors: []
last_motion_errors: []
```

已新增并实机验证 FCI 直连末端笛卡尔速度键盘控制：

```text
safe_controls/build/keyboard_cartesian_velocity
```

默认：

```text
linear velocity: 0.06 m/s
watchdog: 120 ms
keys: w/s = +/-X, a/d = +/-Y, r/f = +/-Z
orientation velocity: 0
```

短测内容：

```text
r: +Z up
z_before: 0.278072 m
z_after: 0.283448 m
current_errors: []
last_motion_errors: []
```

已把 Franka Hand 控制并入 `keyboard_cartesian_velocity`：

```text
[: close gripper by 5 mm
]: open gripper by 5 mm
g: grasp object and hold
o: fully open gripper
speed: 0.04 m/s
```

实机测试：

```text
close: width 0.078121 -> 0.0733451 m, reached=true
open:  width 0.0731225 -> 0.0779332 m, reached=true
final width: 0.0781204 m
current_errors: []
last_motion_errors: []
```

已按用户要求修正 `g` 抓取判定。当前默认：

```text
grasp closes toward: 0 m
success rule: final gripper width > 0.01 m
failure rule: final gripper width <= 0.01 m, then open to max_width
force: 30 N
```

实机测试：

```text
sdk_grasped=true
width_rule_grasped=true
width 0.0788105 -> 0.0231856 m
final width: 0.0231876 m
is_grasped=true
```

新增搬运容灾设计：

```text
optional payload mass arg: keyboard_cartesian_velocity <host> <velocity> <watchdog_ms> <payload_mass_kg>
example: safe_controls/build/keyboard_cartesian_velocity 192.168.0.110 0.06 120 0.2
carry mode: successful g scales manual Cartesian velocity to 50%
t: safe lift +Z by 0.05 m at 0.025 m/s
successful g: automatically requests the same 0.05 m safe lift
safe lift settle: ignore manual translation, command zero velocity, wait 0.35 s
safe lift joint-limit guard: refuse lift if any joint is within 0.08 rad of limit
control exception: print state and attempt automaticErrorRecovery()
q exit: stop Cartesian control, open gripper to max_width, then exit
diagonal motion: independent X/Y/Z key watchdogs, normalized combined velocity
latched multi-axis mode: m toggles, space stops translation
```

新增 evdev 真正按下/松开输入模式：

```text
sudo safe_controls/build/keyboard_cartesian_velocity 192.168.0.110 0.06 120 0.2
default input device: /dev/input/by-path/platform-i8042-serio-0-event-kbd
behavior: w/a/s/d/r/f key-down sets axis, key-up clears axis
result: multiple keys can be held together, releasing all keys stops immediately
```

`keyboard_cartesian_velocity` now defaults to evdev input. Passing `none` as the
fifth argument forces terminal fallback.

当前用户 `ww` 不在 `input` 组，普通权限下不可读 `/dev/input/event3`，所以 evdev
模式需要 `sudo` 或把用户加入 `input` 组后重新登录。

已实机验证 `t` 自动上提：

```text
safe lift started from z=0.129929 m
safe lift finished, dz=0.0300297 m
final z=0.160936 m
current_errors: []
last_motion_errors: []
```

已实机验证 `q` 退出自动松爪：

```text
Opening gripper before exit.
open command width 0.0738172 -> 0.0788079 m, reached=true, is_grasped=false
final gripper width: 0.0788138 m
```

已实机验证斜向移动：

```text
input: alternating w+d key repeats
start O_T_EE: [0.198533, 0.453469, 0.184611]
final O_T_EE: [0.203496, 0.448465, 0.184579]
current_errors: []
last_motion_errors: []
```

普通终端通常只 repeat 最后一个按住的普通键，因此新增锁存多轴模式来稳定组合速度：

```text
m: toggle latched multi-axis mode
w then d: X/Y diagonal motion stays active
space: stop translation
q: open gripper and quit
```

已实机验证锁存斜向移动：

```text
input: m, w, d, wait, space, q
start O_T_EE: [0.0343188, 0.518094, 0.164547]
final O_T_EE: [0.214275, 0.338135, 0.16447]
current_errors: []
last_motion_errors: []
```

修复 `q` 在锁存运动中直接退出导致的 libfranka discontinuity：

```text
previous error:
cartesian_motion_generator_velocity_discontinuity
cartesian_motion_generator_acceleration_discontinuity

fix:
q sets target velocity to zero, ramps command to zero using acceleration limit,
then returns MotionFinished.
```

已实机复测：

```text
input: m, w, d, q while moving
exit code: 0
robot_mode: "Idle"
current_errors: []
last_motion_errors: []
```

本地相机 + Franka q 的 `--no-policy` dry-run 已跑通，并保存：

```text
dryrun_logs/openpi_droid_current_no_policy.json
```

当前阻塞：`127.0.0.1:8000` policy server 不可达。需要重新启动 AutoDL policy
server 或 SSH tunnel 后，才能继续 OpenPI policy 推理和 guarded step loop。

下一步：

1. 重新建立 AutoDL/OpenPI policy server 到本机 `127.0.0.1:8000` 的连接。
2. 将外置相机重新摆位，让夹爪、目标物和主要操作区域进入 `/dev/video4` 中央视野。
3. 在人工确认安全后，运行 `tiny_gripper_move` 做 2 mm 关闭/打开测试。
4. policy server 恢复后，先 dry-run，再继续 `openpi_guarded_step_loop.py` 的人工确认短闭环。
