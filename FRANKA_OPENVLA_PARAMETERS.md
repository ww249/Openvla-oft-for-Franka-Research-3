# Franka OpenVLA 参数总表

更新时间：2026-07-15

本文集中记录当前 Franka FR3 数据采集、OpenVLA-OFT 数据转换、训练和实机推理部署相关参数。后续改参数时优先同步本文，避免采集、训练、部署三边不一致。

## 1. 任务与硬件

| 项 | 当前值 |
| --- | --- |
| 任务语言 | `pick up the banana and place it into the plate` |
| 机器人 | Franka Research 3 / Franka Hand |
| 机器人 IP | `192.168.0.110` |
| 控制方式 | libfranka FCI |
| 外置相机 | `/dev/video4` |
| 相机采集分辨率 | `1280 x 720` |
| 相机编码 | `rgb8` |
| 键盘 evdev | `/dev/input/by-path/platform-i8042-serio-0-event-kbd` |
| 默认 reset 配置 | `safe_controls/config/franka_reset_default_q.txt` |

## 2. ROS 数据采集参数

### 2.1 Raw ROS2 topic

| Topic | 目标频率 | 内容 |
| --- | ---: | --- |
| `/camera/image_raw` | 30 Hz | 1280x720 RGB 图像 |
| `/camera/camera_info` | 30 Hz | 相机信息 |
| `/joint_states` | 100 Hz | 7 关节状态 |
| `/franka/proprio_json` | 100 Hz | 15D proprio |
| `/franka/robot_state_json` | 100 Hz | Franka robot state |
| `/franka/ee_pose_json` | 100 Hz | 末端位姿 |
| `/franka/gripper_state_json` | 100 Hz | 夹爪状态 |
| `/teleop/action_json` | 10 Hz | 7D action |

实际采集时 state/joint 可能略低于 100 Hz，例如约 88 Hz；只要转换到 10 Hz 时状态连续、无大段缺失，一般仍可用。

### 2.2 一键采集脚本默认值

脚本：`scripts/start_franka_collection.sh`

| 参数 | 默认值 |
| --- | --- |
| `TASK` | `pick up the banana and place it into the plate` |
| `CAMERA_INDEX` | `4` |
| `CAMERA_WIDTH` | `1280` |
| `CAMERA_HEIGHT` | `720` |
| `CAMERA_FPS` | `30` |
| `ROBOT_HOST` | `192.168.0.110` |
| `LINEAR_SPEED` | `0.045 m/s` |
| `WATCHDOG_MS` | `120 ms` |
| `PAYLOAD_MASS` | `0.0 kg` |
| `STATE_JSONL` | `datasets/live/franka_fci_state.jsonl` |
| `OUTPUT_DIR` | `datasets/rosbags` |
| bridge `--publish-rate-hz` | `100` |
| bridge `--action-rate-hz` | `10` |

### 2.3 手动四终端命令参数

相机：

```bash
ros2 run franka_data_collection opencv_camera_publisher \
  --camera 4 \
  --width 1280 \
  --height 720 \
  --fps 30 \
  --encoding rgb8
```

状态桥：

```bash
ros2 run franka_data_collection state_jsonl_bridge \
  --state-jsonl datasets/live/franka_fci_state.jsonl \
  --publish-rate-hz 100 \
  --action-rate-hz 10
```

录制器：

```bash
ros2 run franka_data_collection episode_bag_recorder \
  --task "pick up the banana and place it into the plate" \
  --output-dir datasets/rosbags \
  --camera-fps 30 \
  --control-rate-hz 100 \
  --action-rate-hz 10 \
  --topics \
  /camera/image_raw \
  /camera/camera_info \
  /joint_states \
  /teleop/action_json \
  /franka/ee_pose_json \
  /franka/proprio_json \
  /franka/robot_state_json \
  /franka/gripper_state_json
```

键盘控制：

```bash
sudo safe_controls/build/keyboard_cartesian_velocity \
  192.168.0.110 \
  0.045 \
  120 \
  0.0 \
  /dev/input/by-path/platform-i8042-serio-0-event-kbd \
  datasets/live/franka_fci_state.jsonl
```

## 3. OpenVLA 数据格式与转换参数

### 3.1 RLDS / OpenVLA-OFT 目标格式

| 项 | 当前值 |
| --- | --- |
| 转换目标频率 | `10 Hz` |
| 图像尺寸 | `224 x 224 x 3` |
| 图像格式 | RGB |
| 图像 resize | OpenVLA-OFT 风格：JPEG round-trip -> Lanczos resize -> 0.9 center crop -> 224 |
| proprio 维度 | `15` |
| action 维度 | `7` |
| action chunk 长度 | `16` |
| action 坐标系 | `franka_base` / `fr3_link0` |
| 每步 RLDS action | `[7]` |
| 训练时 action chunk | dataloader 构造 `[16, 7]` |

### 3.2 Proprio 布局

```text
[q1, q2, q3, q4, q5, q6, q7,
 ee_x, ee_y, ee_z,
 ee_qx, ee_qy, ee_qz, ee_qw,
 gripper_width]
```

### 3.3 Action 布局

```text
[dx, dy, dz, drx, dry, drz, gripper_action]
```

约定：

```text
dx/dy/dz:       Franka base 坐标系下的末端平移 delta，单位 m
drx/dry/drz:    末端旋转 delta
gripper_action: 1=open, -1=close/grasp, 0=hold/no-op
```

### 3.4 ROS bag 到 OpenVLA intermediate

```bash
ros2 run franka_data_collection convert_rosbag_to_openvla \
  --input datasets/rosbags \
  --output-dir datasets/openvla_intermediate \
  --target-hz 10 \
  --action-chunk-size 16
```

正常输出：

```text
datasets/openvla_intermediate/<episode_id>/
  images/000000.jpg
  images/000001.jpg
  data.jsonl
  metadata.json
```

正常检查项：

```text
image_size = [224, 224]
image_resize = openvla-oft
proprio 长度 = 15
action 长度 = 7
action_chunk 长度 = 16
missing_action = 0 或非常少
missing_proprio = 0
```

## 4. 当前数据集拆分

数据位置：

```text
本地移动硬盘:
/media/ww/WIN_DATA/Datasets/openvla-for-franka3

服务器:
/root/autodl-tmp/openvla-for-franka3/datasets/rlds
```

只使用成功 episode。按 episode 目录名时间戳从早到晚排序：

| Split | Episode 数 | Step 数 | 用途 |
| --- | ---: | ---: | --- |
| `easy/train` | 150 | 35371 | easy 训练 |
| `easy/test` | 10 | 2389 | easy 保留测试集，不能进训练 |
| `hard/train` | 47 | 11678 | hard 训练 |
| 合计 | 207 | 49438 | 成功 episode 总量 |

TFDS / RLDS builder：

| Dataset name | Split | Episode 数 |
| --- | --- | ---: |
| `franka3_banana_plate_easy_success` | `train` | 150 |
| `franka3_banana_plate_easy_success` | `test` | 10 |
| `franka3_banana_plate_hard_success` | `train` | 47 |
| `franka3_banana_plate_non_holdout_success` | `train` | 197 |
| `franka3_banana_plate_non_holdout_success` | `test` | 10 |

保留测试集原则：

```text
easy/test 的 10 条数据绝对不能混入训练。
训练 easy: 只用 franka3_banana_plate_easy_success train。
训练 hard: 用 hard train，或从 easy checkpoint 继续训 hard。
训练 easy+hard 合并: 用 franka3_banana_plate_non_holdout_success train。
```

## 5. 训练参数

### 5.1 基础模型与方法

| 项 | 当前值 |
| --- | --- |
| 基础模型 | `openvla/openvla-7b` |
| 方法 | OpenVLA-OFT LoRA |
| GPU 目标 | RTX PRO 6000 96GB |
| 图像输入 | 单第三视角 RGB |
| 图像尺寸 | 224x224 |
| `num_images_in_input` | `1` |
| `use_proprio` | `True` |
| proprio 维度 | `15` |
| action 维度 | `7` |
| action chunk | `16` |
| loss | L1 regression |
| `use_l1_regression` | `True` |
| `use_diffusion` | `False` |
| `use_film` | `False` |
| `image_aug` | `True` |
| LoRA rank | `32` |
| LoRA dropout | `0.0`，从 checkpoint 名称记录 |
| batch size | `4` |
| learning rate | `5e-4` |
| decay 前步数 | `30000` |
| val 频率 | `5000` |
| save 频率 | `5000` |
| save latest only | `False` |

### 5.2 Easy 训练配置

```bash
CUDA_VISIBLE_DEVICES=0 torchrun --standalone --nnodes 1 --nproc-per-node 1 \
  vla-scripts/finetune.py \
  --vla_path openvla/openvla-7b \
  --data_root_dir /root/autodl-tmp/openvla-for-franka3/datasets/rlds \
  --dataset_name franka3_banana_plate_easy_success \
  --run_root_dir /root/autodl-tmp/openvla-for-franka3/checkpoints/openvla_oft_franka3_easy_no_noops \
  --use_l1_regression True \
  --use_diffusion False \
  --use_film False \
  --num_images_in_input 1 \
  --use_proprio True \
  --batch_size 4 \
  --learning_rate 5e-4 \
  --num_steps_before_decay 30000 \
  --max_steps 50005 \
  --use_val_set True \
  --val_freq 5000 \
  --save_freq 5000 \
  --save_latest_checkpoint_only False \
  --image_aug True \
  --lora_rank 32 \
  --run_id_note franka3--banana_plate--easy--no_noops--parallel_dec--16_acts_chunk--continuous_acts--L1_regression--3rd_person_img--proprio_state
```

当前实机主要使用：

```text
easy50000
```

对应 checkpoint：

```text
/root/autodl-tmp/openvla-for-franka3/checkpoints/openvla_oft_franka3_easy_no_noops/
openvla-7b+franka3_banana_plate_easy_success+b4+lr-0.0005+lora-r32+dropout-0.0--image_aug--franka3--banana_plate--easy--no_noops--parallel_dec--16_acts_chunk--continuous_acts--L1_regression--3rd_person_img--proprio_state--50000_chkpt
```

### 5.3 Hard 训练配置

当前代码支持：

```text
hard80000
```

对应 checkpoint：

```text
/root/autodl-tmp/openvla-for-franka3/checkpoints/openvla_oft_franka3_hard_eval_split_from_easy_no_noops/
openvla-7b-franka3-banana-plate-hard-eval-split-from-easy-50000-no-noops--80000_chkpt
```

hard 的 unnorm key：

```text
franka3_banana_plate_hard_success_eval_split
```

## 6. 策略服务器参数

服务器当前默认连接信息：

| 参数 | 当前值 |
| --- | --- |
| SSH host | `connect.weste.seetacloud.com` |
| SSH port | `23845` |
| SSH user | `root` |
| remote root | `/root/autodl-tmp/openvla-for-franka3` |
| policy server script | `/root/autodl-tmp/openvla-for-franka3/scripts/franka_openvla_policy_server.py` |
| remote policy host | `127.0.0.1` |
| remote policy port | `8777` |
| local tunnel 默认端口 | `18777` |
| 当前常用 local port | `18778` |

服务器启动参数：

```bash
python /root/autodl-tmp/openvla-for-franka3/scripts/franka_openvla_policy_server.py \
  --host 127.0.0.1 \
  --port 8777 \
  --checkpoint <checkpoint_path> \
  --unnorm-key <unnorm_key> \
  --lora-rank 32 \
  --center-crop
```

policy server 配置：

| 项 | 当前值 |
| --- | --- |
| `load_in_8bit` | `False` |
| `load_in_4bit` | `False` |
| `use_film` | `False` |
| `lora_rank` | `32` |
| `num_images_in_input` | `1` |
| `use_proprio` | `True` |
| `use_l1_regression` | `True` |
| `use_diffusion` | `False` |
| `num_diffusion_steps_train` | `50`，保留字段，当前 diffusion 关闭 |
| `num_diffusion_steps_inference` | `50`，保留字段，当前 diffusion 关闭 |
| `center_crop` | `True` |
| `NUM_ACTIONS_CHUNK` | `16` |
| `ACTION_DIM` | `7` |
| `PROPRIO_DIM` | `15` |

unnorm key 自动映射：

```text
easy50000 -> franka3_banana_plate_easy_success
hard80000 或 checkpoint 路径包含 hard -> franka3_banana_plate_hard_success_eval_split
```

说明：如果服务器当前没有 GPU，只能做文件检查、脚本同步和环境检查，不能实际加载 OpenVLA 7B checkpoint 推理或训练。

## 7. 实机推理参数

### 7.1 `franka_vla_interactive.py` 默认参数

| 参数 | 默认值 |
| --- | --- |
| `--robot-host` | `192.168.0.110` |
| `--camera` | `4` |
| `--width` | `1280` |
| `--height` | `720` |
| `--warmup` | `10` frames |
| `--camera-warmup-seconds` | `3.0` |
| `--prompt` | `pick up the banana and place it into the plate` |
| `--unnorm-key` | `auto` |
| `--state-jsonl` | `datasets/live/franka_vla_state.jsonl` |
| `--log-jsonl` | `dryrun_logs/franka_vla_interactive.jsonl` |
| `--max-steps` | `240` |
| `--control-hz` | `10.0` |
| `--replan-steps` | `2` |
| `--temporal-mode` | `temporal_ensemble` |
| `--ensemble-decay` | `0.6` |
| `--trans-deadband` | `0.0005 m` |
| `--rot-deadband` | `0.002` |
| `--gripper-deadband` | `0.2` |
| `--max-delta-trans` | `0.0045 m` |
| `--action-scale` | `1.0` |
| `--max-delta-rot` | `0.050` |
| `--max-velocity-trans` | `0.045 m/s` |
| `--max-velocity-rot` | `0.40 rad/s` |
| `--open-threshold` | `0.2` |
| `--close-threshold` | `-0.2` |
| `--policy-timeout` | `30.0 s` |
| `--policy-request-retries` | `3` |
| `--policy-retry-delay` | `0.75 s` |
| `--executor-max-runtime` | `1200.0 s` |
| `--remote-checkpoint` | `easy50000` |
| `--remote-host` | `connect.weste.seetacloud.com` |
| `--remote-port` | `23845` |
| `--remote-user` | `root` |
| `--remote-policy-port` | `8777` |
| `--ssh-connect-retries` | `5` |

### 7.2 当前推荐断点测试参数

脚本：`robot_runtime/franka_vla_breakpoint_recorder.py`

```bash
cd ~/Codes/Franka
export FRANKA_VLA_SSH_PASSWORD='<服务器 SSH 密码>'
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

推荐命令和脚本默认值的差异：

| 参数 | 脚本默认 | 推荐实机测试 |
| --- | ---: | ---: |
| `local-port` | 18778 | 18778 |
| `max-delta-trans` | 0.0045 | 0.0045 |
| `action-scale` | 1.0 | 1.0 |
| `temporal-mode` | temporal_ensemble | temporal_ensemble |
| `replan-steps` | 2 | 1 |
| `camera-warmup-seconds` | 3.0 | 3.0 |
| `executor-max-runtime` | 1200 | 1200 |
| `max-steps` | 120 | 300 |
| `record-every-step` | True | False |

### 7.3 Action 后处理

模型返回 action chunk，形状应为：

```text
[16, 7]
```

后处理顺序：

1. 校验 action chunk 形状和 NaN/Inf。
2. 平移 deadband：`abs(dx/dy/dz) < 0.0005` 置 0。
3. 旋转 deadband：`abs(drx/dry/drz) < 0.002` 置 0。
4. 平移每步 clip：`[-0.0045, 0.0045] m`。
5. 旋转每步 clip：`[-0.050, 0.050]`。
6. gripper 离散化：

```text
raw gripper < -0.2 -> -1 close
-0.2 <= raw gripper <= 0.2 -> 0 hold
raw gripper > 0.2 -> 1 open
```

7. 当前只保留统一速度比例：

```text
action[:3] *= --action-scale
```

不再使用下移阶段、释放前阶段的不同速度参数。

8. 转速度：

```text
velocity[:6] = action[:6] * control_hz
```

然后限幅：

```text
平移速度 <= 0.045 m/s
旋转速度 <= 0.40 rad/s
```

说明：如果设置 `--max-velocity-trans`，可能导致某一步预测位移没有在一个 0.1s 控制周期内完整执行。当前推荐值和 `max_delta_trans=0.0045`、`control_hz=10` 对齐，因为 `0.0045 * 10 = 0.045 m/s`。

### 7.4 Temporal ensemble / action chunk 执行

可选模式：

| 模式 | 含义 |
| --- | --- |
| `open_loop` | 每次请求 chunk 后顺序执行前 `replan_steps` 步 |
| `latest` | 使用最新 chunk 对应当前 step 的 action |
| `temporal_ensemble` | 对历史多个 chunk 对当前 step 的预测做指数加权平均 |

当前推荐：

```text
temporal_mode = temporal_ensemble
ensemble_decay = 0.6
replan_steps = 1
control_hz = 10
```

`replan_steps=1` 表示每执行 1 个控制 step 就重新看一帧图像、读取一次 proprio、请求一次策略。控制周期目标为 10 Hz，即 0.1 秒一步；实际会受策略推理和网络延时影响。

Temporal ensemble 权重：

```text
越新的 chunk 权重越大，旧 chunk 权重按 ensemble_decay ** age 衰减。
夹爪命令不平均，直接使用最新有效 chunk 的离散夹爪命令。
```

### 7.5 模型输入 payload

本地发送给服务器：

```json
{
  "image": "base64 JPEG",
  "prompt": "pick up the banana and place it into the plate",
  "instruction": "pick up the banana and place it into the plate",
  "unnorm_key": "franka3_banana_plate_easy_success",
  "proprio": [15 floats],
  "state": [15 floats]
}
```

图像路径：

```text
相机原图: 1280x720 RGB
本地发送前: JPEG quality=95 -> Lanczos resize 到 224x224
服务器 OpenVLA-OFT: center_crop=True
```

## 8. 实机测试记录输出

断点测试 session 根目录：

```text
robot_runtime/test_runs/breakpoint_sessions/<timestamp>/
```

每段 VLA run：

```text
runs/<timestamp>_easy50000/
  frames/
  observations.jsonl
  chunks.jsonl
  steps.jsonl
  policy_calls.jsonl
  gripper_events.jsonl
  latency.jsonl
  manifest.json
  end_status.json
```

字段用途：

| 文件 | 内容 |
| --- | --- |
| `observations.jsonl` | 每次请求策略时的图像、policy image、proprio、ee_xyz、gripper_width |
| `chunks.jsonl` | 每次策略返回的 raw chunk 和 processed chunk |
| `steps.jsonl` | 每个执行 step 的 planned action、实际 action、速度命令、gripper command |
| `policy_calls.jsonl` | 完整模型输入输出 |
| `gripper_events.jsonl` | close 或 gripper 状态变化时的完整输入输出和机器人状态 |
| `latency.jsonl` | 每个控制 step 的各环节耗时 |
| `end_status.json` | 结束原因、执行步数、延时统计 |

延时字段：

```text
camera_read_dt
policy_image_dt
proprio_dt
policy_dt
postprocess_dt
record_io_dt
planner_next_dt
execute_send_dt
loop_before_sleep_dt
loop_total_dt
period_overrun_dt
```

## 9. 当前需要重点保持一致的参数

| 类别 | 参数 | 当前值 |
| --- | --- | --- |
| 采集 | camera raw | 1280x720, 30 Hz |
| 采集 | state/proprio | 100 Hz target |
| 采集 | action | 10 Hz |
| 转换 | target_hz | 10 |
| 转换 | image | 224x224 RGB |
| 转换 | proprio_dim | 15 |
| 转换 | action_dim | 7 |
| 转换/训练 | action_chunk | 16 |
| 训练 | dataset easy | `franka3_banana_plate_easy_success` |
| 训练 | train split | easy 前 150 条成功 |
| 训练 | test split | easy 后 10 条成功，禁止训练 |
| 训练 | lr | 5e-4 |
| 训练 | batch | 4 |
| 训练 | LoRA rank | 32 |
| 推理 | prompt | `pick up the banana and place it into the plate` |
| 推理 | checkpoint | `easy50000` |
| 推理 | unnorm_key | `franka3_banana_plate_easy_success` |
| 推理 | control_hz | 10 |
| 推理 | temporal_mode | temporal_ensemble |
| 推理 | replan_steps | 推荐 1 |
| 推理 | max_delta_trans | 0.0045 m |
| 推理 | max_velocity_trans | 0.045 m/s |
| 推理 | action_scale | 1.0 |
| 推理 | gripper deadband | 0.2 |
| 推理 | camera warmup | 3.0 s |
