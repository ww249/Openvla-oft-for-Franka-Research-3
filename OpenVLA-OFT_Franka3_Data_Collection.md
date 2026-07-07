# OpenVLA-OFT 用于 Franka3 单第三视角相机的数据采集方案

适用场景：

- 机器人：Franka Research 3 / Franka3
- 任务类型：Franka-Tabletop 桌面操作，例如 `pick up the banana and place it into the plate`
- 相机：1 个第三视角 RGB 相机
- 是否使用 proprio：建议使用
- 模型路线：OpenVLA-OFT 微调
- 推荐配置：`num_images_in_input=1`，`use_proprio=True`

---

## 1. 总体结论

OpenVLA-OFT 可以用于：

```text
单第三视角图像 + 语言指令 + proprio → action chunk
```

你现在建议采用：

```text
输入：
  full_image: 第三视角 RGB 图像
  task_description: 语言指令
  proprio: 当前机器人本体状态

输出：
  actions: 未来若干步动作，shape = [chunk_size, action_dim]
```

第一版建议：

```text
chunk_size = 8
proprio_dim = 8
action_dim = 7
```

其中：

```text
proprio = [ee_x, ee_y, ee_z, ee_qx, ee_qy, ee_qz, ee_qw, gripper_width]
action  = [dx, dy, dz, drx, dry, drz, gripper_action]
```

---

## 2. 需要采集哪些数据

### 2.1 必须采集的数据

| 数据类型 | 字段名建议 | 是否必须 | 说明 |
|---|---|---:|---|
| 第三视角图像 | `full_image` | 必须 | 当前时刻 RGB 图像 |
| 语言指令 | `task_description` / `instruction` | 必须 | 每条 episode 的任务描述 |
| 动作命令 | `action_cmd` / `action` | 必须 | 训练目标，建议 7 维 |
| 机器人状态 | `proprio` | 强烈建议 | 当前末端位姿 + 夹爪宽度 |
| 时间戳 | `timestamp` | 必须 | 用于图像、状态、动作对齐 |
| episode 编号 | `episode_id` | 必须 | 每条完整示范一个 episode |
| step 编号 | `step_id` | 后处理生成 | 每条 episode 内从 0 递增 |
| 结束标记 | `done` / `is_terminal` | 必须 | episode 最后一步为 True |
| 成功标记 | `success` | 强烈建议 | 用于筛选成功轨迹和评估 |

### 2.2 强烈建议原始 rosbag 里一起记录的数据

| 数据 | ROS2 topic 示例 | 说明 |
|---|---|---|
| 相机图像 | `/camera/color/image_raw` 或 `/image_raw` | 单第三视角 RGB 图像 |
| 相机内参 | `/camera/color/camera_info` | 后续标定、debug 用 |
| 关节状态 | `/joint_states` | 7 个关节角和速度 |
| Franka 状态 | `/franka_robot_state_broadcaster/robot_state` | 包含机器人状态，topic 名按你的驱动为准 |
| TF | `/tf`, `/tf_static` | 后处理末端位姿时有用 |
| 夹爪状态 | `/franka_gripper/joint_states` 或你的 gripper topic | 记录夹爪宽度/状态 |
| 末端位姿 | `/ee_pose` | 建议你自己发布，便于后处理 |
| 实际发送动作 | `/action_cmd` | 最关键，记录你真实发给机器人的动作命令 |

> 最重要的是 `/action_cmd`。训练最好用“当时真实发送给机器人的动作命令”，不要只靠后处理用两帧末端位姿相减来估计动作。

---

## 3. 相机设置

### 3.1 推荐相机参数

推荐第一版：

```text
分辨率：1280 × 720
帧率：15 Hz
格式：MJPG
保存：原始图像保留 1280×720，训练时再 resize/crop
```

不要直接只保存 224×224，因为后面可能需要重新裁剪、调试失败原因、改变图像预处理方式。

### 3.2 相机摆放

建议：

```text
位置：桌面前方偏左或偏右 30°～45°
高度：略高于桌面和夹爪工作高度
角度：斜向下看操作区域
画面中心：夹爪、香蕉、目标盘子/篮子
画面范围：覆盖抓取点、移动路径、放置点
```

不需要拍完整机械臂。画面优先级：

```text
夹爪两指 > 被操作物体 > 目标区域 > 运动路径 > 腕部/前臂 > 整条机械臂
```

避免：

```text
纯俯视：高度信息弱
纯侧视：遮挡严重
离太远：resize 后物体和夹爪太小
离太近：机械臂运动容易出画
相机移动：训练和推理分布不一致
```

第一阶段相机不要随机移动。相机位置、焦距、曝光、白平衡尽量固定。

---

## 4. proprio 格式

第一版建议用 8 维 proprio：

```text
proprio = [
  ee_x,
  ee_y,
  ee_z,
  ee_qx,
  ee_qy,
  ee_qz,
  ee_qw,
  gripper_width
]
```

说明：

| 字段 | 类型 | 单位 | 坐标系/说明 |
|---|---|---|---|
| `ee_x` | float32 | m | robot base frame |
| `ee_y` | float32 | m | robot base frame |
| `ee_z` | float32 | m | robot base frame |
| `ee_qx` | float32 | 无 | 末端姿态四元数 |
| `ee_qy` | float32 | 无 | 末端姿态四元数 |
| `ee_qz` | float32 | 无 | 末端姿态四元数 |
| `ee_qw` | float32 | 无 | 末端姿态四元数 |
| `gripper_width` | float32 | m | Franka Hand 当前开合宽度 |

原始数据里也可以额外保存：

```text
q: 7 维关节角
dq: 7 维关节速度
tau_J: 关节力矩，如果驱动提供
ee_pose: 位置 + 四元数
gripper_width: 夹爪宽度
gripper_state: open / closed / moving / grasped
```

但模型第一版先只用 `ee_pose + gripper_width`，不要把输入搞得太复杂。

---

## 5. action 格式

第一版建议 7 维动作：

```text
action = [
  dx,
  dy,
  dz,
  drx,
  dry,
  drz,
  gripper_action
]
```

说明：

| 维度 | 含义 | 单位 | 建议 |
|---|---|---|---|
| `dx` | 末端相对 x 位移 | m | robot base frame |
| `dy` | 末端相对 y 位移 | m | robot base frame |
| `dz` | 末端相对 z 位移 | m | robot base frame |
| `drx` | 末端相对旋转 x | rad | 小角度旋转 |
| `dry` | 末端相对旋转 y | rad | 小角度旋转 |
| `drz` | 末端相对旋转 z | rad | 小角度旋转 |
| `gripper_action` | 夹爪动作 | 归一化 | 建议 `1=open, -1=close` |

### 5.1 action 记录原则

训练时最好使用：

```text
action_t = 当前时刻真实发送给机器人的动作命令
```

也就是遥操作/控制器实际发给 Franka 的命令，而不是后处理估算的动作。

不推荐只用：

```text
action_t = ee_pose_{t+1} - ee_pose_t
```

因为这会混入控制器跟踪误差、时间对齐误差和接触过程中的非理想运动。

### 5.2 action 安全限幅

15Hz 控制时，建议推理执行前做限幅：

```text
|dx, dy, dz| 每步不超过 0.005m～0.02m
|drx, dry, drz| 每步不超过几度
workspace 限制必须开启
gripper_action 必须统一开闭方向
```

---

## 6. episode 和 step

### 6.1 episode 是什么

一次完整示范就是一个 episode：

```text
episode_000001:
  开始：机械臂在安全初始姿态，香蕉和盘子摆好
  过程：接近 → 抓取 → 抬起 → 移动 → 放下 → 张开夹爪
  结束：成功或失败后停止
```

`episode_id` 可以由计算机生成。推荐命名：

```text
banana_place_20260707_153012
banana_place_20260707_153245
```

第一版建议：**一条 demonstration 一个 rosbag 文件夹**。rosbag 文件夹名就是 `episode_id`。

### 6.2 step 是什么

step 是 episode 内每一个控制时刻的编号。15Hz 下：

```text
1 秒 ≈ 15 个 step
10 秒 ≈ 150 个 step
```

`step_id` 不需要在 ROS 里专门录 topic，后处理时按照时间顺序生成：

```text
step_id = 0, 1, 2, ..., T-1
```

训练样本语义必须是：

```text
image_t + proprio_t + instruction → action_t
```

如果使用 action chunk：

```text
image_t + proprio_t + instruction → [action_t, action_{t+1}, ..., action_{t+7}]
```

---

## 7. 推荐原始数据目录结构

建议每条 episode 保存为：

```text
franka_banana_raw/
  banana_place_20260707_153012/
    metadata.json
    rosbag/
      metadata.yaml
      *.db3

  banana_place_20260707_153245/
    metadata.json
    rosbag/
      metadata.yaml
      *.db3
```

`metadata.json` 示例：

```json
{
  "episode_id": "banana_place_20260707_153012",
  "task_name": "banana_place",
  "instruction": "pick up the banana and place it into the plate",
  "success": true,
  "camera_device": "/dev/video4",
  "camera_resolution": "1280x720",
  "camera_fps": 15,
  "camera_format": "MJPG",
  "robot": "Franka Research 3",
  "gripper": "Franka Hand",
  "control_rate_hz": 15,
  "operator": "ww",
  "notes": "banana random in 20cm x 20cm area; plate fixed"
}
```

---

## 8. rosbag2 录制命令模板

每条示范单独录一个 bag：

```bash
EP=banana_place_$(date +%Y%m%d_%H%M%S)
mkdir -p ~/franka_banana_raw/$EP

ros2 bag record \
  -o ~/franka_banana_raw/$EP/rosbag \
  /camera/color/image_raw \
  /camera/color/camera_info \
  /joint_states \
  /tf \
  /tf_static \
  /franka_robot_state_broadcaster/robot_state \
  /franka_gripper/joint_states \
  /ee_pose \
  /action_cmd
```

如果你的 topic 名不同，先用：

```bash
ros2 topic list
```

确认实际 topic 名。

> 注意：`/ee_pose` 和 `/action_cmd` 很可能需要你自己写节点发布。尤其 `/action_cmd` 最重要，它记录每一步真实发送给机器人的 7 维动作。

---

## 9. 中间训练数据格式

建议先从 rosbag 转成一个容易检查的中间格式，再转 RLDS/TFDS。

目录：

```text
franka_banana_intermediate/
  episode_000001/
    images/
      000000.jpg
      000001.jpg
      000002.jpg
    data.jsonl
    metadata.json
```

`data.jsonl` 每行一个 step：

```json
{"step_id": 0, "timestamp": 1720000000.123, "image_path": "images/000000.jpg", "instruction": "pick up the banana and place it into the plate", "proprio": [0.45, 0.02, 0.31, 0.0, 0.7, 0.0, 0.7, 0.075], "action": [0.005, -0.002, -0.004, 0.0, 0.0, 0.01, -1.0], "done": false}
{"step_id": 1, "timestamp": 1720000000.190, "image_path": "images/000001.jpg", "instruction": "pick up the banana and place it into the plate", "proprio": [0.451, 0.019, 0.306, 0.0, 0.7, 0.0, 0.7, 0.075], "action": [0.004, -0.002, -0.005, 0.0, 0.0, 0.01, -1.0], "done": false}
```

之后再从这个中间格式转换成 OpenVLA-OFT 训练需要的 RLDS/TFDS 数据集。

---

## 10. OpenVLA-OFT 训练配置建议

你的目标配置：

```text
num_images_in_input = 1
use_proprio = True
use_l1_regression = True
use_diffusion = False
use_film = False
image_aug = True
lora_rank = 32
action_dim = 7
chunk_size = 8
```

训练命令模板：

```bash
torchrun --standalone --nnodes 1 --nproc-per-node X vla-scripts/finetune.py \
  --vla_path openvla/openvla-7b \
  --data_root_dir /PATH/TO/YOUR/RLDS/DATASETS/ \
  --dataset_name franka_banana_no_noops \
  --run_root_dir /PATH/TO/YOUR/CHECKPOINTS/ \
  --use_l1_regression True \
  --use_diffusion False \
  --use_film False \
  --num_images_in_input 1 \
  --use_proprio True \
  --batch_size 1 \
  --learning_rate 5e-4 \
  --num_steps_before_decay 100000 \
  --max_steps 50000 \
  --save_freq 5000 \
  --save_latest_checkpoint_only False \
  --image_aug True \
  --lora_rank 32 \
  --run_id_note franka3_single_3rd_person_img_with_proprio_banana_place
```

> 如果显存足够，可以增大 batch size；如果显存不足，用 batch size 1 + gradient accumulation。

---

## 11. 数据采集流程

### 11.1 采集前准备

1. 固定相机支架，确保任务全程夹爪、香蕉、盘子不出画。
2. 确认相机实时画面稳定，建议 `1280×720@15Hz MJPG`。
3. 确认 Franka3 开机、解锁、FCI/ROS2 控制正常。
4. 确认 Franka Hand 初始化正常。
5. 确认 `/action_cmd` topic 能记录真实动作。
6. 确认 `/ee_pose` topic 正常发布。
7. 先录 3 条测试 rosbag，回放检查同步和画面。

### 11.2 每条 demonstration 流程

1. 生成新的 `episode_id`。
2. 摆放香蕉和盘子。
3. 写入 `metadata.json`，包含指令、相机配置、是否成功等。
4. 开始 `ros2 bag record`。
5. 遥操作 Franka3 完成任务。
6. 停止 rosbag。
7. 人工标记 `success=true/false`。
8. 简单回放检查是否录完整。

### 11.3 后处理流程

1. 读取 rosbag。
2. 按时间戳对齐 image、proprio、action。
3. 以 action 控制频率为主，统一到 15Hz 或 10Hz。
4. 生成 step_id。
5. 过滤开始和结束的长时间 no-op。
6. 保存中间格式：images + data.jsonl + metadata.json。
7. 统计 action normalization。
8. 转换成 RLDS/TFDS。
9. 用小脚本可视化检查 10 条 episode。
10. 开始 OpenVLA-OFT 微调。

---

## 12. 物体随机化策略

### 第一阶段：先跑通

```text
数据量：30～50 条成功轨迹
香蕉位置：20cm × 20cm 小范围随机
香蕉朝向：0°/30°/60°/90° 或小范围随机
盘子位置：固定
相机位置：固定
背景光照：固定
语言指令：1～3 个模板
```

目标：先让模型在固定桌面设置下稳定完成任务。

### 第二阶段：扩大泛化

```text
数据量：再加 50～100 条成功轨迹
香蕉位置：扩大到 30cm × 30cm
香蕉朝向：全角度随机
盘子位置：10cm × 10cm 小范围随机
初始机械臂姿态：轻微随机
语言指令：3～5 个模板
```

### 第三阶段：测试泛化，不要一开始混进训练

```text
换香蕉大小
换盘子/碗
加入少量无关物体
轻微改变光照
换语言说法
```

---

## 13. 数据质量检查清单

每批数据采完后检查：

```text
[ ] 图像能正常回放
[ ] 图像没有明显卡顿/丢帧
[ ] 夹爪、香蕉、目标区域全程没有出画
[ ] resize/crop 后仍能看清夹爪和物体
[ ] image_t、proprio_t、action_t 时间对齐
[ ] action_cmd 没有缺帧
[ ] gripper_action 开闭方向一致
[ ] ee_pose 没有异常跳变
[ ] episode 起止位置正确
[ ] success 标记正确
[ ] no-op 已合理过滤
[ ] action 统计没有异常极值
```

---

## 14. 最常见坑

### 14.1 只录状态，不录动作命令

只录 `/joint_states` 或 `/ee_pose` 不够。训练目标最好是你实际发给机器人的 `action_cmd`。

### 14.2 图像和动作错位

必须是：

```text
当前图像 + 当前 proprio → 当前要执行的 action
```

不要错成：

```text
当前图像 → 上一帧已经执行完的 action
```

### 14.3 相机每次动一点

第一阶段相机必须固定。训练和推理视角不一致会显著降低成功率。

### 14.4 BGR/RGB 混乱

OpenCV 默认 BGR，模型通常需要 RGB。训练和推理要统一。

### 14.5 gripper 方向反了

必须统一：

```text
1 = open
-1 = close
```

或者反过来，但全数据、训练、推理必须一致。

### 14.6 动作尺度没归一化

必须保存 action normalization 信息。否则模型输出反归一化错误，真机会动作太大或太小。

---

## 15. 第一版推荐采集目标

```text
任务：pick up the banana and place it into the plate
相机：1 个第三视角，1280×720，15Hz，MJPG
proprio：末端位姿四元数 + gripper_width，8 维
action：末端 delta pose + gripper_action，7 维
控制频率：15Hz
第一批：50 条成功轨迹
第二批：累计到 100～150 条成功轨迹
训练：OpenVLA-OFT LoRA，num_images_in_input=1，use_proprio=True
评估：至少 20 次真机 rollout，记录成功率和失败原因
```

---

## 16. 参考资料

- OpenVLA-OFT 项目页：https://openvla-oft.github.io/
- OpenVLA-OFT GitHub：https://github.com/moojink/openvla-oft
- OpenVLA-OFT LIBERO 说明：https://github.com/moojink/openvla-oft/blob/main/LIBERO.md
- OpenVLA-OFT 论文：https://arxiv.org/abs/2502.19645
- OpenVLA 项目页：https://openvla.github.io/

