# OpenVLA-OFT LoRA 微调完整教程：Franka Research 3 ROS rosbag → RLDS → RTX PRO 6000 训练

> 目标：把当前 Franka Research 3 + 单第三视角相机采集的 ROS rosbag 成功数据，转换成 OpenVLA-OFT 可训练的 RLDS/TFDS 数据集，并使用 RTX PRO 6000 进行 OpenVLA-OFT LoRA 微调。
>
> 这份文档是给 Codex 执行/改代码用的。不要把缺失 action 填 0；不要在原始 RLDS step 里直接存 `16 x 7` action chunk；每个 step 存 `action.shape == (7,)`，action chunk 由 OpenVLA-OFT dataloader 根据 `NUM_ACTIONS_CHUNK=16` 构造。

---

## 0. 官方依据与本项目决策

OpenVLA-OFT 官方流程要点：

1. OpenVLA-OFT 的 OFT recipe 使用：parallel decoding、action chunking、continuous action、L1 regression。
2. 官方 ALOHA 教程流程是：先预处理原始机器人数据，再转换成 OpenVLA fine-tuning 兼容的 RLDS 数据集，再在 `configs.py`、`transforms.py`、`mixtures.py` 注册数据集。
3. 官方要求在训练前设置对应机器人的 action chunk size，例如 `prismatic/vla/constants.py` 里的 `NUM_ACTIONS_CHUNK`。
4. 官方建议：action chunk 大约覆盖 1 秒左右是一个好的默认值。你的配置是 10Hz + chunk=16，即 1.6 秒，第一版可以先用，但后续可以对比 chunk=8。
5. LIBERO 官方数据集名里有 `no_noops`，意思是过滤了 near-zero/no-op 动作样本。你的数据里如果开头/结尾没有动作，必须裁掉，不能把缺失 action 补成 0。

官方参考链接：

- OpenVLA-OFT 项目页：`https://openvla-oft.github.io/`
- OpenVLA-OFT GitHub：`https://github.com/moojink/openvla-oft`
- 官方 ALOHA 教程：`https://raw.githubusercontent.com/moojink/openvla-oft/main/ALOHA.md`
- 官方 LIBERO 教程：`https://raw.githubusercontent.com/moojink/openvla-oft/main/LIBERO.md`
- 官方 Setup：`https://raw.githubusercontent.com/moojink/openvla-oft/main/SETUP.md`
- 官方 RLDS builder 示例：`https://github.com/moojink/rlds_dataset_builder`

---

## 1. 当前采集数据配置

### 1.1 任务指令

```text
pick up the banana and place it into the plate
```

### 1.2 机器人

```text
Robot: Franka Research 3
Robot IP: 192.168.0.110
Action coordinate frame: Franka base / fr3_link0
```

### 1.3 相机

```text
Device: /dev/video4
Raw resolution: 1280 x 720
Encoding: rgb8
ROS publish rate: 30 Hz
Topic: /camera/image_raw
```

### 1.4 原始 rosbag 路径

逻辑路径：

```bash
datasets/rosbags
```

实际路径：

```bash
/media/ww/WIN_DATA/Datasets/openvla-for-franka3/rosbags
```

### 1.5 必录 topic 与目标频率

| topic | 原始频率 | 用途 |
|---|---:|---|
| `/camera/image_raw` | 30 Hz | 第三视角 RGB 图像 |
| `/camera/camera_info` | 30 Hz | 相机参数，训练暂不直接用 |
| `/joint_states` | 100 Hz | 关节状态备份 |
| `/franka/proprio_json` | 100 Hz | 训练用 proprio 主来源 |
| `/franka/robot_state_json` | 100 Hz | 机器人状态备份 |
| `/franka/ee_pose_json` | 100 Hz | 末端位姿备份 |
| `/franka/gripper_state_json` | 100 Hz | 夹爪状态备份 |
| `/teleop/action_json` | 10 Hz | 训练 action 标签主来源 |

### 1.6 proprio 维度

`proprio_dim = 15`

```text
[q1, q2, q3, q4, q5, q6, q7,
 ee_x, ee_y, ee_z,
 ee_qx, ee_qy, ee_qz, ee_qw,
 gripper_width]
```

### 1.7 action 维度

`action_dim = 7`

```text
[dx, dy, dz, drx, dry, drz, gripper_action]
```

坐标系：Franka base / `fr3_link0`。

夹爪约定：

```text
 1  = open
-1  = close / grasp
 0  = no-op
```

### 1.8 目标训练参数

```yaml
target_hz: 10
image_size: [224, 224]
image_encoding: RGB
proprio_dim: 15
action_dim: 7
action_chunk_size: 16
action_chunk_shape_at_training_time: [16, 7]
```

注意：`action_chunk_shape_at_training_time = [16, 7]` 不等于 RLDS 每个 step 直接存 `[16,7]`。RLDS 每一步仍存 `action: [7]`。

---

## 2. 推荐项目目录

建议在你的项目根目录下组织如下：

```bash
openvla-for-franka3/
  datasets/
    rosbags -> /media/ww/WIN_DATA/Datasets/openvla-for-franka3/rosbags
    processed_npz/
      franka3_banana_plate/
        easy_success/
          train/
          val/
          test/
        head_success/
          train/
          val/
          test/
        all_success/
          train/
          val/
          test/
    rlds/
      franka3_banana_plate_easy_success/
      franka3_banana_plate_head_success/
      franka3_banana_plate_all_success/
    manifests/
      franka3_banana_plate_manifest.csv
      franka3_banana_plate_quality_report.json
  scripts/
    inspect_rosbags.py
    rosbag_to_npz.py
    split_manifest.py
    sanity_check_npz.py
    sanity_check_rlds.py
  rlds_dataset_builder/
    franka3_banana_plate_all_success/
      franka3_banana_plate_all_success_dataset_builder.py
      conversion_utils.py
  openvla-oft/
```

---

## 3. 数据分类规则

用户说明：

```text
前 160 条是 easy 任务数据。
后面成功的数据是 head 任务数据。
只使用成功数据。
```

这里保留 `head` 作为类别名。如果实际想表达的是 `hard`，请统一把 `head_success` 改成 `hard_success`，避免后续混淆。

### 3.1 episode 分类

| 条件 | difficulty | 是否进入训练 |
|---|---|---|
| `episode_id <= 160` 且成功 | `easy` | 是 |
| `episode_id > 160` 且成功 | `head` | 是 |
| 失败数据 | `failed` | 第一版不用 |
| 中间 action 缺失严重 | `invalid_missing_action` | 第一版不用 |

### 3.2 推荐 split

按 episode 切分，不要按 step 随机切分。

对 easy 前 160 条：

```text
train: 130
val:   15
test:  15
```

对 head 成功数据：

```text
train: 80%
val:   10%
test:  10%
```

最终建议建立三个 dataset：

```text
franka3_banana_plate_easy_success
franka3_banana_plate_head_success
franka3_banana_plate_all_success
```

第一版训练顺序：

```text
Stage 1: 只训 easy_success，验证 pipeline 是否跑通。
Stage 2: 训 all_success，得到最终策略。
Stage 3: 如果 head 更重要，可以从 all_success 或 easy checkpoint 继续训 head_success。
```

---

## 4. 缺 action 的处理规则

这是本项目最重要的质量控制。

### 4.1 绝对禁止

不要这样做：

```python
missing_action = np.zeros(7)
```

原因：模型会把缺失 action 当成真实 no-op 学进去，真机上容易出现“看见香蕉但不动”。

### 4.2 开头缺 action

常见现象：相机和 robot state 已经开始录，teleop action 还没开始发。

处理：

```text
从第一帧合法 action 附近开始保留。
开头无 action / 长时间静止段直接裁掉。
```

### 4.3 结尾缺 action

常见现象：任务完成后，人停止 teleop，但相机和 state 还在录。

处理：

```text
裁掉最后无 action 的部分。
并且因为 action_chunk_size=16，最后不足 16 个 future action 的 step 不能作为训练起点。
```

### 4.4 中间缺 action

中间缺 action 影响最大。

推荐规则：

```text
如果中间 action gap <= 0.2s：丢弃受影响窗口。
如果中间连续缺 action > 0.5s：把 episode 切成两个 segment，或者整条丢弃。
```

由于 chunk=16，一个缺失 action 会影响它前面最多 15 个训练起点。因此转换时要用 action validity mask 做窗口过滤。

### 4.5 时间同步阈值

以 10Hz 目标时间轴为主。对每个目标时间 `t`，找最近消息。

| 数据 | 最近邻容忍阈值 |
|---|---:|
| image | `<= 0.05s` |
| proprio | `<= 0.03s` |
| action | `<= 0.06s` |

不满足阈值则该 step 无效。

### 4.6 有效训练起点判定

对第 `i` 个 step，只有满足以下条件才可作为训练样本起点：

```text
image_i 有效
proprio_i 有效
action_i 有效
未来 action_i ... action_{i+15} 全部有效且时间连续
```

但保存 RLDS 时仍然保存每个有效 step 的 `action: [7]`。chunk 只是用来决定哪些 step 可保留，以及训练时由 dataloader 构造。

---

## 5. ROS rosbag → preprocessed NPZ

建议先把 rosbag 转成干净的 `.npz` 或 `.hdf5`，再转 RLDS。这样方便做质量检查。

### 5.1 每条 NPZ 的目标字段

每个 episode/segment 保存一个文件：

```python
{
    "images": uint8 array, shape [T, 224, 224, 3], RGB,
    "proprio": float32 array, shape [T, 15],
    "actions": float32 array, shape [T, 7],
    "timestamps": float64 array, shape [T],
    "valid_action": bool array, shape [T],
    "language_instruction": str,
    "episode_id": int,
    "difficulty": str,        # easy / head
    "success": bool,
    "source_bag": str,
    "target_hz": int,
    "action_dim": int,
    "proprio_dim": int,
    "action_chunk_size": int,
    "trim_start_sec": float,
    "trim_end_sec": float,
    "missing_action_ratio": float,
}
```

### 5.2 图像处理

原始图像是 `1280 x 720`，目标是 `224 x 224 RGB`。

推荐：先中心裁剪成正方形，再 resize 到 224。

```text
1280 x 720
center crop -> 720 x 720
resize -> 224 x 224
```

不要把 16:9 直接拉伸到 1:1，否则物体和夹爪比例会变形。

如果你之后真机推理时也用同样相机输入，必须使用完全一致的 crop + resize 逻辑。

### 5.3 `rosbag_to_npz.py` 参数建议

```bash
python scripts/rosbag_to_npz.py \
  --rosbag_dir /media/ww/WIN_DATA/Datasets/openvla-for-franka3/rosbags \
  --out_dir datasets/processed_npz/franka3_banana_plate \
  --instruction "pick up the banana and place it into the plate" \
  --target_hz 10 \
  --image_size 224 \
  --action_chunk_size 16 \
  --easy_until_episode_id 160 \
  --head_label head \
  --only_success True \
  --image_topic /camera/image_raw \
  --proprio_topic /franka/proprio_json \
  --action_topic /teleop/action_json \
  --image_tolerance_sec 0.05 \
  --proprio_tolerance_sec 0.03 \
  --action_tolerance_sec 0.06 \
  --max_mid_action_gap_sec 0.50
```

### 5.4 Codex 需要实现的转换逻辑伪代码

```python
def convert_one_bag(bag_path, episode_id):
    # 1. 读取 topics
    image_msgs = read_topic(bag_path, "/camera/image_raw")
    proprio_msgs = read_topic(bag_path, "/franka/proprio_json")
    action_msgs = read_topic(bag_path, "/teleop/action_json")

    # 2. 解析 JSON
    # proprio_json -> np.float32[15]
    # action_json -> np.float32[7]

    # 3. 确定 difficulty
    difficulty = "easy" if episode_id <= 160 else "head"

    # 4. 以 target_hz=10 建立时间轴
    # 起点建议用第一个合法 action 的 timestamp
    # 终点建议用最后一个合法 action 的 timestamp
    t_grid = np.arange(first_action_time, last_action_time, 0.1)

    # 5. 对每个 t 找最近 image/proprio/action
    for t in t_grid:
        image = nearest(image_msgs, t, tolerance=0.05)
        proprio = nearest(proprio_msgs, t, tolerance=0.03)
        action = nearest(action_msgs, t, tolerance=0.06)
        valid = image is not None and proprio is not None and action is not None

    # 6. 去掉开头/结尾无效 step
    # 7. 对中间 action gap 做 split 或丢弃窗口
    # 8. 生成 segment，每个 segment 至少要有 action_chunk_size + 1 个有效 step
    # 9. 保存 .npz
```

---

## 6. RLDS/TFDS 目标格式

### 6.1 每个 RLDS step 的结构

OpenVLA-OFT 训练用 RLDS。每个 step 建议如下：

```python
step = {
    "observation": {
        "image": np.ndarray,      # uint8, [224, 224, 3]
        "state": np.ndarray,      # float32, [15]
    },
    "action": np.ndarray,         # float32, [7]
    "discount": np.float32(1.0),
    "reward": np.float32(i == T - 1),
    "is_first": np.bool_(i == 0),
    "is_last": np.bool_(i == T - 1),
    "is_terminal": np.bool_(i == T - 1),
    "language_instruction": "pick up the banana and place it into the plate",
}
```

### 6.2 episode metadata

```python
sample = {
    "steps": episode,
    "episode_metadata": {
        "file_path": source_npz_path,
        "episode_id": str(episode_id),
        "difficulty": difficulty,
        "source_bag": source_bag,
    },
}
```

### 6.3 TFDS feature spec

```python
features=tfds.features.FeaturesDict({
    "steps": tfds.features.Dataset({
        "observation": tfds.features.FeaturesDict({
            "image": tfds.features.Image(
                shape=(224, 224, 3),
                dtype=np.uint8,
                encoding_format="jpeg",
                doc="Third-person RGB observation.",
            ),
            "state": tfds.features.Tensor(
                shape=(15,),
                dtype=np.float32,
                doc="Franka3 proprio: 7 joints + EE xyz + EE quaternion + gripper width.",
            ),
        }),
        "action": tfds.features.Tensor(
            shape=(7,),
            dtype=np.float32,
            doc="Franka base-frame delta EEF action + gripper action.",
        ),
        "discount": tfds.features.Scalar(dtype=np.float32),
        "reward": tfds.features.Scalar(dtype=np.float32),
        "is_first": tfds.features.Scalar(dtype=np.bool_),
        "is_last": tfds.features.Scalar(dtype=np.bool_),
        "is_terminal": tfds.features.Scalar(dtype=np.bool_),
        "language_instruction": tfds.features.Text(),
    }),
    "episode_metadata": tfds.features.FeaturesDict({
        "file_path": tfds.features.Text(),
        "episode_id": tfds.features.Text(),
        "difficulty": tfds.features.Text(),
        "source_bag": tfds.features.Text(),
    }),
})
```

---

## 7. RLDS builder 示例

在 `rlds_dataset_builder/franka3_banana_plate_all_success/` 下创建：

```text
franka3_banana_plate_all_success_dataset_builder.py
conversion_utils.py
```

可以从官方 `moojink/rlds_dataset_builder` 复制 `MultiThreadedDatasetBuilder` 相关工具。

### 7.1 builder 核心示例

```python
from typing import Iterator, Tuple, Any
import glob
import os
import numpy as np
import tensorflow as tf
import tensorflow_datasets as tfds

from franka3_banana_plate_all_success.conversion_utils import MultiThreadedDatasetBuilder

INSTRUCTION = "pick up the banana and place it into the plate"


def _generate_examples(paths) -> Iterator[Tuple[str, Any]]:
    def _parse_example(npz_path):
        data = np.load(npz_path, allow_pickle=True)

        images = data["images"]          # [T, 224, 224, 3], uint8
        proprio = data["proprio"]        # [T, 15], float32
        actions = data["actions"]        # [T, 7], float32

        episode_id = str(data["episode_id"].item()) if data["episode_id"].shape == () else str(data["episode_id"])
        difficulty = str(data["difficulty"].item()) if data["difficulty"].shape == () else str(data["difficulty"])
        source_bag = str(data["source_bag"].item()) if data["source_bag"].shape == () else str(data["source_bag"])
        language_instruction = str(data["language_instruction"].item()) if data["language_instruction"].shape == () else INSTRUCTION

        assert images.ndim == 4 and images.shape[1:] == (224, 224, 3), images.shape
        assert proprio.ndim == 2 and proprio.shape[1] == 15, proprio.shape
        assert actions.ndim == 2 and actions.shape[1] == 7, actions.shape
        assert images.shape[0] == proprio.shape[0] == actions.shape[0]

        T = actions.shape[0]
        episode = []
        for i in range(T):
            episode.append({
                "observation": {
                    "image": images[i].astype(np.uint8),
                    "state": proprio[i].astype(np.float32),
                },
                "action": actions[i].astype(np.float32),
                "discount": np.float32(1.0),
                "reward": np.float32(i == (T - 1)),
                "is_first": np.bool_(i == 0),
                "is_last": np.bool_(i == (T - 1)),
                "is_terminal": np.bool_(i == (T - 1)),
                "language_instruction": language_instruction,
            })

        sample = {
            "steps": episode,
            "episode_metadata": {
                "file_path": npz_path,
                "episode_id": episode_id,
                "difficulty": difficulty,
                "source_bag": source_bag,
            },
        }
        return npz_path, sample

    for p in paths:
        ret = _parse_example(p)
        if ret is not None:
            yield ret


class franka3_banana_plate_all_success(MultiThreadedDatasetBuilder):
    VERSION = tfds.core.Version("1.0.0")
    RELEASE_NOTES = {"1.0.0": "Initial release."}

    N_WORKERS = 16
    MAX_PATHS_IN_MEMORY = 64
    PARSE_FCN = _generate_examples

    def _info(self) -> tfds.core.DatasetInfo:
        return self.dataset_info_from_configs(
            features=tfds.features.FeaturesDict({
                "steps": tfds.features.Dataset({
                    "observation": tfds.features.FeaturesDict({
                        "image": tfds.features.Image(
                            shape=(224, 224, 3),
                            dtype=np.uint8,
                            encoding_format="jpeg",
                            doc="Third-person RGB observation.",
                        ),
                        "state": tfds.features.Tensor(
                            shape=(15,),
                            dtype=np.float32,
                            doc="Franka3 proprio state.",
                        ),
                    }),
                    "action": tfds.features.Tensor(
                        shape=(7,),
                        dtype=np.float32,
                        doc="Franka3 base-frame delta EEF action + gripper action.",
                    ),
                    "discount": tfds.features.Scalar(dtype=np.float32),
                    "reward": tfds.features.Scalar(dtype=np.float32),
                    "is_first": tfds.features.Scalar(dtype=np.bool_),
                    "is_last": tfds.features.Scalar(dtype=np.bool_),
                    "is_terminal": tfds.features.Scalar(dtype=np.bool_),
                    "language_instruction": tfds.features.Text(),
                }),
                "episode_metadata": tfds.features.FeaturesDict({
                    "file_path": tfds.features.Text(),
                    "episode_id": tfds.features.Text(),
                    "difficulty": tfds.features.Text(),
                    "source_bag": tfds.features.Text(),
                }),
            })
        )

    def _split_paths(self):
        base = "datasets/processed_npz/franka3_banana_plate/all_success"
        return {
            "train": sorted(glob.glob(os.path.join(base, "train", "*.npz"))),
            "val": sorted(glob.glob(os.path.join(base, "val", "*.npz"))),
            "test": sorted(glob.glob(os.path.join(base, "test", "*.npz"))),
        }
```

### 7.2 build RLDS

在 `rlds_dataset_builder/` 下执行：

```bash
cd rlds_dataset_builder

tfds build franka3_banana_plate_all_success \
  --data_dir ../datasets/rlds
```

构建完成后，目录大概是：

```text
datasets/rlds/franka3_banana_plate_all_success/1.0.0/
```

---

## 8. 在 OpenVLA-OFT 中注册数据集

官方 ALOHA 教程要求 RLDS 转完后在以下三个文件注册：

```text
prismatic/vla/datasets/rlds/oxe/configs.py
prismatic/vla/datasets/rlds/oxe/transforms.py
prismatic/vla/datasets/rlds/oxe/mixtures.py
```

并且在：

```text
prismatic/vla/constants.py
```

设置当前机器人的 action/proprio/chunk constants。

### 8.1 修改 `constants.py`

在 `prismatic/vla/constants.py` 中新增：

```python
FRANKA3_CONSTANTS = {
    "NUM_ACTIONS_CHUNK": 16,
    "ACTION_DIM": 7,
    "PROPRIO_DIM": 15,
    "ACTION_PROPRIO_NORMALIZATION_TYPE": NormalizationType.BOUNDS_Q99,
}
```

原因：你的 action 是相对末端 delta action，建议先沿用 LIBERO/BRIDGE 类似的 `BOUNDS_Q99`，不要套用 ALOHA absolute joint action 的 `BOUNDS` 逻辑。

然后修改平台检测：

```python
def detect_robot_platform():
    cmd_args = " ".join(sys.argv).lower()
    if "franka3" in cmd_args or "franka" in cmd_args:
        return "FRANKA3"
    elif "libero" in cmd_args:
        return "LIBERO"
    elif "aloha" in cmd_args:
        return "ALOHA"
    elif "bridge" in cmd_args:
        return "BRIDGE"
    else:
        return "LIBERO"
```

再加上：

```python
if ROBOT_PLATFORM == "LIBERO":
    constants = LIBERO_CONSTANTS
elif ROBOT_PLATFORM == "ALOHA":
    constants = ALOHA_CONSTANTS
elif ROBOT_PLATFORM == "BRIDGE":
    constants = BRIDGE_CONSTANTS
elif ROBOT_PLATFORM == "FRANKA3":
    constants = FRANKA3_CONSTANTS
```

确认训练启动时日志打印：

```text
Using FRANKA3 constants:
 NUM_ACTIONS_CHUNK = 16
 ACTION_DIM = 7
 PROPRIO_DIM = 15
 ACTION_PROPRIO_NORMALIZATION_TYPE = NormalizationType.BOUNDS_Q99
```

如果不是 FRANKA3，说明 dataset name 或 run args 没有包含 `franka3`，需要修。

### 8.2 修改 `configs.py`

Codex 需要在 `configs.py` 里仿照 ALOHA/Bridge/LIBERO 的已有 entry 新增一个 dataset config。

目标语义：

```python
"franka3_banana_plate_all_success": {
    "image_obs_keys": {
        "primary": "image",
        "secondary": None,
        "wrist": None,
    },
    "depth_obs_keys": {
        "primary": None,
        "secondary": None,
        "wrist": None,
    },
    "state_obs_keys": ["state"],
    "state_encoding": "custom/proprio_15d",   # 具体枚举/写法按仓库已有结构适配
    "action_encoding": "eef_delta_pos_rot_gripper_7d",  # 按已有 ActionEncoding 适配
}
```

注意：不同版本 `configs.py` 对 `StateEncoding` / `ActionEncoding` 的写法可能不一样。Codex 应该先打开当前仓库里的 `configs.py`，复制最接近的 Bridge/LIBERO 单相机 + 7D action entry，然后只改：

```text
image key -> image
state key -> state
action dim -> 7
state/proprio dim -> 15
dataset name -> franka3_banana_plate_all_success
```

### 8.3 修改 `transforms.py`

新增 transform 函数，目标是把 RLDS step 转成 OpenVLA-OFT dataloader 期望的统一字段。

伪代码：

```python
def franka3_banana_plate_dataset_transform(trajectory):
    trajectory["observation"]["image_primary"] = trajectory["observation"]["image"]
    trajectory["observation"]["proprio"] = trajectory["observation"]["state"]
    trajectory["action"] = trajectory["action"]
    trajectory["task"]["language_instruction"] = trajectory["language_instruction"]
    return trajectory
```

具体变量名必须以当前仓库 `transforms.py` 的已有函数为准。Codex 要复制最接近的 ALOHA/Bridge transform，改字段名。

### 8.4 修改 `mixtures.py`

新增 mixture：

```python
"franka3_banana_plate_easy_success": [
    ("franka3_banana_plate_easy_success", 1.0),
]

"franka3_banana_plate_head_success": [
    ("franka3_banana_plate_head_success", 1.0),
]

"franka3_banana_plate_all_success": [
    ("franka3_banana_plate_all_success", 1.0),
]
```

如果你希望 easy/head 混合但加权，可以设置：

```python
"franka3_banana_plate_curriculum_mix": [
    ("franka3_banana_plate_easy_success", 0.5),
    ("franka3_banana_plate_head_success", 0.5),
]
```

第一版建议不加复杂权重，直接 `all_success`。

---

## 9. OpenVLA-OFT 环境安装

官方 Setup 使用 Python 3.10，并安装 FlashAttention 2.5.5。

```bash
conda create -n openvla-oft python=3.10 -y
conda activate openvla-oft

# 按本机 CUDA 版本安装 PyTorch
pip3 install torch torchvision torchaudio

git clone https://github.com/moojink/openvla-oft.git
cd openvla-oft
pip install -e .

pip install packaging ninja
ninja --version; echo $?
pip install "flash-attn==2.5.5" --no-build-isolation
```

如果环境里 ROS 包和训练包冲突，建议：

```text
rosbag 转 npz 用 ROS 环境。
OpenVLA-OFT 训练用 openvla-oft conda 环境。
二者分开。
```

---

## 10. RTX PRO 6000 LoRA 训练配置

你的数据约为：

```text
150 条 x 20s x 10Hz ≈ 30,000 step
```

推荐先训练 30K 到 50K steps，不要一上来 150K。

### 10.1 Stage 1：只训 easy_success

```bash
cd /path/to/openvla-oft
conda activate openvla-oft

export CUDA_VISIBLE_DEVICES=0
export HF_HOME=/media/ww/WIN_DATA/hf_cache
export TRANSFORMERS_CACHE=/media/ww/WIN_DATA/hf_cache

CUDA_VISIBLE_DEVICES=0 torchrun --standalone --nnodes 1 --nproc-per-node 1 vla-scripts/finetune.py \
  --vla_path openvla/openvla-7b \
  --data_root_dir /media/ww/WIN_DATA/Datasets/openvla-for-franka3/rlds \
  --dataset_name franka3_banana_plate_easy_success \
  --run_root_dir /media/ww/WIN_DATA/Datasets/openvla-for-franka3/checkpoints/openvla_oft_franka3_easy \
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
  --run_id_note franka3--banana_plate--easy--parallel_dec--16_acts_chunk--continuous_acts--L1_regression--3rd_person_img--proprio_state
```

RTX PRO 6000 96GB 可以先用 `batch_size=4`。如果显存明显有余，再尝试 `batch_size=8`。

### 10.2 Stage 2：训 all_success

```bash
CUDA_VISIBLE_DEVICES=0 torchrun --standalone --nnodes 1 --nproc-per-node 1 vla-scripts/finetune.py \
  --vla_path openvla/openvla-7b \
  --data_root_dir /media/ww/WIN_DATA/Datasets/openvla-for-franka3/rlds \
  --dataset_name franka3_banana_plate_all_success \
  --run_root_dir /media/ww/WIN_DATA/Datasets/openvla-for-franka3/checkpoints/openvla_oft_franka3_all_success \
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
  --run_id_note franka3--banana_plate--all_success--parallel_dec--16_acts_chunk--continuous_acts--L1_regression--3rd_person_img--proprio_state
```

### 10.3 推荐 checkpoint

重点测试：

```text
10K
20K
30K
50K
```

不一定最后的 50K 最好。机器人 BC 策略可能 loss 更低但真机成功率下降。

---

## 11. 训练前 sanity check

### 11.1 NPZ 检查

Codex 实现 `scripts/sanity_check_npz.py`，检查：

```text
images.shape == [T, 224, 224, 3]
images.dtype == uint8
proprio.shape == [T, 15]
actions.shape == [T, 7]
无 NaN / Inf
action 的 dx/dy/dz/drx/dry/drz 范围合理
gripper_action 只在 {-1, 0, 1} 或接近这些值
每条 episode T >= action_chunk_size + 1
开头/结尾没有长静止段
missing_action_ratio 低于阈值
```

命令示例：

```bash
python scripts/sanity_check_npz.py \
  --npz_root datasets/processed_npz/franka3_banana_plate/all_success \
  --action_chunk_size 16 \
  --report_path datasets/manifests/franka3_banana_plate_quality_report.json
```

### 11.2 可视化检查

随机导出 10 条 episode 视频：

```bash
python scripts/visualize_npz_episode.py \
  --npz_path datasets/processed_npz/franka3_banana_plate/all_success/train/episode_000001.npz \
  --out_video /tmp/episode_000001.mp4
```

视频上建议叠加：

```text
episode_id
difficulty
timestep
action: dx dy dz drx dry drz gripper
```

### 11.3 RLDS 检查

Codex 实现 `scripts/sanity_check_rlds.py`，随机读取 RLDS：

```bash
python scripts/sanity_check_rlds.py \
  --data_dir /media/ww/WIN_DATA/Datasets/openvla-for-franka3/rlds \
  --dataset_name franka3_banana_plate_all_success
```

检查输出：

```text
observation/image: uint8 [224,224,3]
observation/state: float32 [15]
action: float32 [7]
language_instruction 正确
train/val/test episode 数正确
```

---

## 12. 推理/部署注意事项

训练时：

```bash
--image_aug True
```

测试/部署时要使用一致的图像处理逻辑。官方 LIBERO 评估强调，如果训练用了 random crop augmentation，测试时 `center_crop=True` 很重要。

部署时命令形式参考：

```bash
python vla-scripts/deploy.py \
  --pretrained_checkpoint /path/to/finetuned/checkpoint \
  --use_l1_regression True \
  --use_film False \
  --num_images_in_input 1 \
  --use_proprio True \
  --center_crop True \
  --unnorm_key franka3_banana_plate_all_success
```

真机执行时注意：

```text
模型输出 action chunk: [16, 7]
10Hz 控制下 chunk=16 约 1.6 秒
可以先 open-loop 执行全部 16 步
更稳的做法是每次只执行前 4~8 步，然后重新观测、重新预测
```

如果执行整段 16 步导致反应慢，可以改：

```text
NUM_ACTIONS_CHUNK = 8
```

并重新训练或至少重新对齐训练/推理配置。

---

## 13. Codex 执行任务清单

请 Codex 按顺序完成：

### Task 1：检查 rosbag

实现：

```bash
python scripts/inspect_rosbags.py --rosbag_dir /media/ww/WIN_DATA/Datasets/openvla-for-franka3/rosbags
```

输出：

```text
每个 bag 的 topic 是否完整
每个 topic 实际频率
每个 bag 时长
action 是否有中断
```

### Task 2：rosbag 转 NPZ

实现：

```bash
python scripts/rosbag_to_npz.py ...
```

要求：

```text
只保留成功数据
episode_id <=160 标记 easy
episode_id >160 标记 head
缺 action 不填 0
开头结尾裁剪
中间缺失切段或丢窗口
保存 manifest.csv 和 quality_report.json
```

### Task 3：检查 NPZ

实现：

```bash
python scripts/sanity_check_npz.py ...
```

### Task 4：构建 RLDS

实现 builder：

```text
rlds_dataset_builder/franka3_banana_plate_all_success/franka3_banana_plate_all_success_dataset_builder.py
```

执行：

```bash
tfds build franka3_banana_plate_all_success --data_dir ../datasets/rlds
```

### Task 5：注册 OpenVLA-OFT 数据集

修改：

```text
prismatic/vla/constants.py
prismatic/vla/datasets/rlds/oxe/configs.py
prismatic/vla/datasets/rlds/oxe/transforms.py
prismatic/vla/datasets/rlds/oxe/mixtures.py
```

确保训练日志显示：

```text
Using FRANKA3 constants
NUM_ACTIONS_CHUNK = 16
ACTION_DIM = 7
PROPRIO_DIM = 15
```

### Task 6：先跑 100 step smoke test

把 `--max_steps` 临时改成 105，确认：

```text
能正常读取 RLDS
能 forward/backward
loss 正常输出
没有维度错误
没有 OOM
```

### Task 7：正式训练

先训：

```text
franka3_banana_plate_easy_success
```

再训：

```text
franka3_banana_plate_all_success
```

保存并测试：

```text
10K / 20K / 30K / 50K checkpoints
```

---

## 14. 常见错误与处理

### 14.1 训练日志显示用了 LIBERO constants

原因：`detect_robot_platform()` 没识别出 FRANKA3。

处理：确保 `dataset_name` 或命令行里包含 `franka3`，并在 `constants.py` 加了：

```python
if "franka3" in cmd_args or "franka" in cmd_args:
    return "FRANKA3"
```

### 14.2 action chunk 维度错误

错误表现：模型期望 `[B, 16, 7]`，但数据出来是 `[B, 16, 16, 7]` 或 `[B, 7]`。

处理：

```text
RLDS 每 step 只存 action [7]
不要在 RLDS 中存 action_chunk [16,7]
chunk 由 dataloader 根据 NUM_ACTIONS_CHUNK 生成
```

### 14.3 模型真机不动

优先检查：

```text
是否把 missing action 补成了 0
是否保留了开头/结尾大量静止帧
是否 action 归一化/反归一化 key 不对
是否 gripper_action 分布异常
```

### 14.4 夹爪动作异常

检查：

```text
gripper_action 是否始终为 0
gripper_action 的 open/close 符号是否和执行器控制代码一致
训练时 -1 close，部署时是否也解释为 close
```

### 14.5 轨迹能动但抓不准

优先检查：

```text
图像 crop/resize 是否训练和部署一致
单相机是否看得清夹爪与香蕉接触
proprio 是否按同样顺序输入
动作坐标系是否确实是 fr3_link0/base
```

---

## 15. 本项目第一版推荐结论

第一版最稳配置：

```text
model: openvla/openvla-7b
method: OpenVLA-OFT LoRA
GPU: RTX PRO 6000 96GB
image: single third-person RGB, 224x224
proprio: 15D
action: 7D base-frame delta EEF + gripper
target_hz: 10
action_chunk_size: 16
loss: L1 regression
diffusion: False
FiLM: False
LoRA rank: 32
batch size: 4 first, then try 8
learning rate: 5e-4
max steps: 30K~50K
checkpoint test: 10K / 20K / 30K / 50K
```

最重要的数据原则：

```text
成功数据保留。
失败数据第一版不用。
开头/结尾缺 action 裁掉。
中间缺 action 丢窗口或切段。
missing action 绝不填 0。
RLDS 每步 action 是 [7]，不是 [16,7]。
```
