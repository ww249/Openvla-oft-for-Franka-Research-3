# OpenPI / Pi-DROID / Franka 接续方案

日期：2026-06-26

目标：把 AutoDL GPU 服务器作为 OpenPI 策略推理或训练端，把本地 Ubuntu / Franka 控制机作为机器人执行端。先验证模型服务和观测格式，再考虑真实运动。

## 1. 结论

- OpenPI 的 DROID 路线和 Franka 有直接关系。DROID 是 Franka 单臂平台，OpenPI 官方提供 `pi05_droid`、`pi0_fast_droid`、`pi0_droid` 等 DROID checkpoint。
- 但“Franka 机械臂”不等于“DROID 完整硬件分布”。DROID checkpoint 默认假设 DROID 风格的相机、夹爪、观测字段、动作空间和归一化统计。
- 你的 Franka Research 3 可以优先走 DROID 路线做启动验证，但真实部署前必须确认相机视角、夹爪接口、动作单位、限速和安全控制。
- 推荐顺序：AutoDL 上跑通 OpenPI policy server -> 本地用 dummy observation 查询 -> 本地采集真实图像和 Franka 状态但不执行动作 -> 再接入限幅后的微小动作控制。

## 2. AutoDL 服务器准备

在 AutoDL 上保留较大的数据目录，例如：

```bash
mkdir -p /root/autodl-tmp/openpi-data
mkdir -p /root/autodl-tmp/openpi-cache
mkdir -p /root/autodl-tmp/openpi-checkpoints
```

建议把 OpenPI、模型缓存、训练输出都放在 `/root/autodl-tmp`，避免系统盘被 checkpoint 和数据集占满。

可以直接使用本仓库脚本：

```bash
bash scripts/autodl_openpi_bootstrap.sh
```

脚本会做这些事：

- 安装 `uv`。
- 克隆或更新 `Physical-Intelligence/openpi`。
- 用 `GIT_LFS_SKIP_SMUDGE=1 uv sync` 安装依赖。
- 设置 `OPENPI_DATA_HOME=/root/autodl-tmp/openpi-cache`。
- 打印 policy server 启动命令。

## 3. 先启动 DROID policy server

优先用 `pi05_droid`，因为它是 OpenPI 当前文档里推荐的 DROID π0.5 checkpoint：

```bash
cd /root/autodl-tmp/openpi
export OPENPI_DATA_HOME=/root/autodl-tmp/openpi-cache
uv run scripts/serve_policy.py policy:checkpoint \
  --policy.config=pi05_droid \
  --policy.dir=gs://openpi-assets/checkpoints/pi05_droid \
  --port=8000
```

如果显存或依赖不合适，再退回：

```bash
uv run scripts/serve_policy.py policy:checkpoint \
  --policy.config=pi0_fast_droid \
  --policy.dir=gs://openpi-assets/checkpoints/pi0_fast_droid \
  --port=8000
```

AutoDL 防火墙和端口映射不稳定时，不要直接把 8000 暴露到公网。更稳的方式是在本地 Franka 控制机上做 SSH 端口转发：

```bash
ssh -N -L 8000:127.0.0.1:8000 root@<AUTODL_HOST> -p <AUTODL_PORT>
```

然后本地访问 `http://127.0.0.1:8000`。

## 4. 本地 Franka 控制机职责

本地控制机只做三件事：

1. 从相机和 Franka 读观测。
2. 调用 AutoDL policy server 得到 action chunk。
3. 通过 `safe_controls` 或后续自定义安全控制层执行限幅后的动作。

当前仓库里的 `safe_controls` 已经适合做 Franka FCI 最小安全验证：

```bash
cmake -S safe_controls -B safe_controls/build \
  -DCMAKE_PREFIX_PATH=/home/ww/.local/lib/python3.10/site-packages/cmeel.prefix
cmake --build safe_controls/build --parallel 4

safe_controls/build/read_state_once 192.168.0.110
safe_controls/build/hold_current_position 192.168.0.110
```

真实接 OpenPI 动作前，先只打印 action，不发给机器人。

如果 AutoDL 的 policy server 已启动，并且本地已经安装 OpenPI client：

```bash
cd /path/to/openpi/packages/openpi-client
pip install -e .
```

可以先运行本仓库的随机观测 smoke test：

```bash
python3 scripts/openpi_droid_random_client.py \
  --host 127.0.0.1 \
  --port 8000 \
  --prompt "pick up the block"
```

这个脚本只发随机图像和零关节状态，用来确认网络、服务和 action shape，不会控制 Franka。

## 5. 观测字段检查

DROID checkpoint 通常需要至少这些信息：

- 外部相机图像，DROID 命名类似 `observation/exterior_image_1_left`。
- 腕部相机图像，DROID 命名类似 `observation/wrist_image_left`。
- Franka proprioceptive state。
- 自然语言 prompt。

接入时要保证：

- 图像是 `uint8`。
- 图像尺寸按 OpenPI 客户端工具缩放，常见输入是 224。
- Franka 关节状态单位是弧度。
- 夹爪状态和动作必须和 DROID/Robotiq 约定对齐；如果你的夹爪不同，零样本动作可能不可靠。

## 6. 安全执行策略

不要直接把 OpenPI 输出接到 Franka。

建议加入这些硬限制：

- 每周期只执行 action chunk 的第一小段，下一周期重新查询策略。
- 关节速度限幅先从非常小开始，例如 `0.03 rad/s` 量级。
- 关节位置单步变化限幅先从 `0.003 rad` 到 `0.01 rad` 量级试。
- 工作空间清空，急停可触达。
- Desk 里 FCI 激活后再运行。
- 首次真实运行只允许一个不会接触物体的 prompt，并且人手保持在急停附近。

## 7. 后续真正要补的代码

本仓库下一步应补一个本地运行时程序，结构如下：

```text
robot_runtime/
  camera_capture.py        # 采集外部相机和腕部相机
  franka_state.py          # 读取 Franka q/dq/O_T_EE/gripper
  policy_client.py         # 调用 AutoDL openpi-client
  action_safety.py         # 动作限幅、滤波、急停条件
  dry_run.py               # 只打印观测和动作
  run_guarded.py           # 经过人工确认后才执行微小动作
```

现在不建议直接写 `run_guarded.py` 的真实动作闭环，因为还缺少相机型号、夹爪型号、OpenPI 返回 action 维度和你的任务数据格式。

当前已经先补了两个 dry-run 工具：

- `robot_runtime/camera_probe.py`：枚举 `/dev/video*` 并保存测试图像。
- `robot_runtime/openpi_droid_dry_run.py`：用真实外部相机图像构造 DROID observation，查询 OpenPI policy server，只打印 action，不控制 Franka。

本机当前相机探测结果：

| 设备 | 结果 | 用途判断 |
|---|---|---|
| `/dev/video0` | 640x480 RGB | 内置摄像头，不作为桌面操作主视角 |
| `/dev/video2` | 640x360 灰度 | 不作为 OpenPI RGB 主视角 |
| `/dev/video4` | 1280x720 RGB | 推荐作为外部相机输入 |
| `/dev/video6` | 1024x512 特殊/深度流 | OpenCV 直接读取不可作为 RGB 输入 |

已完成一次真实 dry-run：

```text
本地 /dev/video4 图像
-> SSH tunnel
-> AutoDL 127.0.0.1:8000
-> pi05_droid policy server
-> actions.shape=(15, 8)
```

其中 DROID action 的含义按 OpenPI 官方实现理解为：

- 前 7 维：DROID joint velocity 风格动作。
- 第 8 维：夹爪信号。
- 当前 `robot_runtime/openpi_droid_dry_run.py` 只做解析、统计、夹爪二值化和很小限幅的预览，不会控制 Franka。

可以保存一次 dry-run JSON 记录：

```bash
python3 robot_runtime/openpi_droid_dry_run.py \
  --camera 4 \
  --host 127.0.0.1 \
  --port 8000 \
  --prompt "pick up the banana" \
  --save-json dryrun_logs/openpi_droid_last.json
```

如果 Franka 已开机、Desk Ready 且 FCI 可读，可以把真实关节角加入 observation，但仍然不执行动作：

```bash
python3 robot_runtime/openpi_droid_dry_run.py \
  --camera 4 \
  --host 127.0.0.1 \
  --port 8000 \
  --robot-host 192.168.0.110 \
  --prompt "pick up the banana" \
  --save-json dryrun_logs/openpi_droid_with_franka_state.json
```

要预览“OpenPI 第一帧 action -> 极小限幅 -> C++ 安全执行器”的命令：

```bash
python3 robot_runtime/openpi_guarded_first_action.py \
  --camera 4 \
  --host 127.0.0.1 \
  --port 8000 \
  --robot-host 192.168.0.110 \
  --prompt "pick up the banana"
```

默认只打印命令，不运动。真正执行必须额外加 `--execute`，并且 C++ 端仍要求手动输入 `Y`。

短闭环测试用：

```bash
python3 robot_runtime/openpi_guarded_step_loop.py \
  --camera 4 \
  --host 127.0.0.1 \
  --port 8000 \
  --robot-host 192.168.0.110 \
  --prompt "pick up the banana" \
  --steps 3
```

每一步都会重新观测、重新推理、只取第一帧 action 并限幅到默认 `0.005 rad/s`，然后进入 C++ 手动确认。

注意：OpenPI 首次 JAX 推理可能较慢，本地 `openpi_droid_dry_run.py` 已禁用 websocket keepalive，避免首轮编译期间客户端超时断开。

## 8. 需要你补充的信息

继续做到真实联调时，需要这些信息：

- AutoDL SSH 地址、端口和登录方式。
- AutoDL 上 openpi 是否已经存在，以及路径。
- 你的外部相机、腕部相机型号和 Linux 设备名。
- 夹爪型号，以及是否能从 Franka FCI 或单独 SDK 读取/控制。
- 你准备让机器人做的第一个任务 prompt。

有了这些信息后，就可以继续写本地 `dry_run` 客户端，并把 AutoDL policy server 和本地 Franka 观测打通。

## 9. 参考

- OpenPI 仓库：`https://github.com/Physical-Intelligence/openpi`
- OpenPI remote inference 文档：`https://github.com/Physical-Intelligence/openpi/blob/main/docs/remote_inference.md`
- Physical Intelligence OpenPI 博文：`https://www.pi.website/blog/openpi`
