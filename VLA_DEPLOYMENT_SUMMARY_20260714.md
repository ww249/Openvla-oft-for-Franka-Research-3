# VLA 实机部署阶段总结 2026-07-14

本文记录今天围绕 Franka FR3 + OpenVLA-OFT 实机部署、调试、记录和回放做的主要修改。

## 当前目标

任务是：

```text
pick up the banana and place it into the plate
```

当前使用 easy 任务训练得到的 checkpoint：

```text
easy50000
```

实机部署方式是：本地读取相机和机器人状态，通过 SSH tunnel 调用服务器上的 OpenVLA policy server，模型返回 action chunk，本地再把 action 转成 Franka 末端速度指令执行。

## 控制策略现状

当前 VLA 控制只保留一个统一的位移缩放参数：

```text
--action-scale
```

已经去掉了下移阶段、释放前阶段的不同速度判断。也就是说现在不会再根据 `descend` 或 `pre_release` 自动切换速度，所有 dx/dy/dz 都统一乘以 `--action-scale`。

当前推荐的断点测试命令：

```bash
cd ~/Codes/Franka
export FRANKA_VLA_SSH_PASSWORD='KCmoUOCHPYdC'
sudo -v

python3 robot_runtime/franka_vla_breakpoint_recorder.py \
  --remote-checkpoint easy50000 \
  --local-port 18778 \
  --max-delta-trans 0.0045 \
  --action-scale 1.0 \
  --temporal-mode temporal_ensemble \
  --replan-steps 1 \
  --camera-warmup-seconds 3.0 \
  --executor-max-runtime 1200 \
  --max-steps 300 \
  --no-record-every-step
```

如果需要整体放慢模型输出的平移位移，只改：

```bash
--action-scale 0.8
```

不要再使用 `--descend-action-scale` 或 `--release-action-scale`，这些参数已经删除。

## 今天完成的功能

1. 加入 VLA 断点测试录制器 `robot_runtime/franka_vla_breakpoint_recorder.py`。
   - 手动模式下按 `v` 进入 VLA。
   - VLA 运行时按 `q` 退出。
   - 可以再次手动调整后按 `v` 重新进入 VLA。
   - 结束后自动生成相邻 VLA run 的对比报告。

2. 加强每次 VLA 测试的记录。
   - `observations.jsonl`：每次模型输入的图像、proprio、末端位置、夹爪宽度。
   - `chunks.jsonl`：每次模型返回的 raw / processed action chunk。
   - `steps.jsonl`：每个执行 step 的 planned action、实际 action、速度命令。
   - `policy_calls.jsonl`：完整策略请求和响应。
   - `gripper_events.jsonl`：夹爪 close 或 open/hold/close 状态变化时的完整输入输出。
   - `latency.jsonl`：相机读取、图像预处理、状态读取、策略推理、执行发送等耗时。
   - `end_status.json`：任务结束原因和延时统计摘要。

3. 加入相机 warmup。
   - 运行 VLA 前等待相机稳定，避免刚打开相机时曝光不稳定直接送进模型。

4. 加入 sudo 保活。
   - hybrid / breakpoint recorder 运行时每 60 秒刷新一次 sudo。
   - 防止长时间 VLA 后回到手动控制时出现 `sudo: 需要密码`。

5. 加入 Franka error recovery 工具。
   - 新增 `safe_controls/build/recover_errors`。
   - 遇到 `communication_constraints_violation`、`Reflex` 等状态时可执行：

```bash
cd ~/Codes/Franka
sudo safe_controls/build/recover_errors 192.168.0.110
```

6. 加强 policy 速度执行器的异常处理。
   - `policy_cartesian_velocity_stream` 遇到 libfranka control error 后会尝试 automatic error recovery。
   - 修复了部分场景下 `terminate called without an active exception` 和 BrokenPipe 后线程退出不干净的问题。

7. 夹爪命令处理保持简单直接。
   - `g < -0.2`：close。
   - `-0.2 <= g <= 0.2`：hold。
   - `g > 0.2`：open。
   - 不再做额外的锁死判断，避免影响最后放下物体。

## 当前观察

1. 分阶段手动接管时，模型在一些关键阶段能给出合理输出。
   - 手动把末端放到香蕉抓取附近后，VLA 能夹住并提起。
   - 手动把香蕉移动到盘子上方后，VLA 能调整位置并打开夹爪。

2. 完全从默认位姿自动执行时，仍可能出现下移过多、移动过远或停不住。
   - 这需要继续通过断点录制数据比较模型输入、输出和实际执行动作。
   - 重点看退出 VLA 前一帧和重新进入 VLA 后第一帧的图像、proprio、action chunk 差异。

3. 目前重点不再放在控制层硬编码阶段，而是把模型输入输出、延时和执行轨迹记录清楚，判断问题来自模型预测、时间对齐还是执行层。

## 验证过的内容

已做的本地验证：

```bash
python3 -m py_compile \
  robot_runtime/franka_vla_interactive.py \
  robot_runtime/franka_keyboard_vla_hybrid.py \
  robot_runtime/franka_vla_breakpoint_recorder.py \
  robot_runtime/openvla_franka_runtime.py
```

也用 mock 模式确认：

```text
steps.jsonl 中只保留 action_scale，不再写 action_phase。
```

## 后续建议

1. 继续用 breakpoint recorder 采几组失败和成功的实机测试。
2. 对比 `policy_calls.jsonl`、`steps.jsonl`、`gripper_events.jsonl` 和 `latency.jsonl`。
3. 优先确认：
   - 模型是否在接近桌面时仍预测下移。
   - action chunk 是否在 temporal ensemble 后被放大或滞后。
   - 是否存在策略请求延时导致的动作过时执行。
   - 夹爪 open / close 是否与视觉阶段一致。
4. 如果模型输出本身没问题，再继续查 action 到速度执行的时间对齐。
