# OpenVLA-OFT Franka3 数据集说明

本文档记录当前 Franka3 香蕉放盘子任务的数据位置、拆分规则、字段格式和后续转换方式。

## 任务

- 任务指令: `pick up the banana and place it into the plate`
- 机器人: Franka Research 3
- 采集数据源: ROS bag
- OpenVLA-OFT 训练准备数据: 已从 ROS bag 转为中间格式，并按 easy / hard / train / test 拆分

## 数据位置

本地移动硬盘:

```bash
/media/ww/WIN_DATA/Datasets/openvla-for-franka3
```

主要目录:

```bash
/media/ww/WIN_DATA/Datasets/openvla-for-franka3/rosbags
/media/ww/WIN_DATA/Datasets/openvla-for-franka3/openvla_intermediate
/media/ww/WIN_DATA/Datasets/openvla-for-franka3/openvla_oft_ready
```

说明:

- `rosbags`: 原始 ROS 采集数据，当前约 404 GiB。
- `openvla_intermediate`: 从 ROS bag 导出的中间 episode 数据。
- `openvla_oft_ready`: 已整理好的 OpenVLA-OFT 训练准备包，当前约 850 MiB。

远程训练服务器数据盘:

```bash
/root/autodl-tmp/openvla-for-franka3/datasets/openvla_oft_ready
```

远程服务器上的这份数据是当前用于训练配置的数据包，大小约 842 MiB。

远程服务器上已经构建好的 RLDS / TFDS 数据:

```bash
/root/autodl-tmp/openvla-for-franka3/datasets/rlds
```

当前大小约 1.2 GiB。

## 当前拆分规则

只使用成功 episode。

按 episode 目录名中的时间戳从早到晚排序后:

- 前 150 条成功数据: `easy/train`
- 接下来的 10 条成功数据: `easy/test`
- 剩余成功数据: `hard/train`

当前统计:

| split | episode 数 | step 数 |
| --- | ---: | ---: |
| easy/train | 150 | 35371 |
| easy/test | 10 | 2389 |
| hard/train | 47 | 11678 |
| 合计 | 207 | 49438 |

重要约束:

- `easy/test` 的 10 条数据是保留测试集，不能混入训练。
- 如果训练 easy 任务，只使用 `easy/train`。
- 如果训练 easy + hard 合并任务，使用 `easy/train + hard/train`，仍然不能包含 `easy/test`。

## 已保留的 easy 测试集

以下 10 条是 easy 测试集，不应进入训练:

```text
20260710_110446_pick_up_the_banana_and_place_it_into_the
20260710_110523_pick_up_the_banana_and_place_it_into_the
20260710_110559_pick_up_the_banana_and_place_it_into_the
20260710_110634_pick_up_the_banana_and_place_it_into_the
20260710_110713_pick_up_the_banana_and_place_it_into_the
20260710_110755_pick_up_the_banana_and_place_it_into_the
20260710_110832_pick_up_the_banana_and_place_it_into_the
20260710_110929_pick_up_the_banana_and_place_it_into_the
20260710_111008_pick_up_the_banana_and_place_it_into_the
20260710_111049_pick_up_the_banana_and_place_it_into_the
```

完整清单在:

```bash
/media/ww/WIN_DATA/Datasets/openvla-for-franka3/openvla_oft_ready/manifests/split_manifest.csv
/media/ww/WIN_DATA/Datasets/openvla-for-franka3/openvla_oft_ready/manifests/split_summary.json
```

服务器上对应位置:

```bash
/root/autodl-tmp/openvla-for-franka3/datasets/openvla_oft_ready/manifests/split_manifest.csv
/root/autodl-tmp/openvla-for-franka3/datasets/openvla_oft_ready/manifests/split_summary.json
```

## OpenVLA-OFT 准备包结构

```bash
openvla_oft_ready/
  intermediate/
    easy_success/
      train/
      test/
    hard_success/
      train/
  manifests/
    split_manifest.csv
    split_summary.json
  rlds_dataset_builder/
    franka3_banana_plate_easy_success/
    franka3_banana_plate_hard_success/
    franka3_banana_plate_non_holdout_success/
```

三个 TFDS / RLDS builder:

- `franka3_banana_plate_easy_success`: easy 任务，包含 `train` 和 `test`。
- `franka3_banana_plate_hard_success`: hard 任务，只包含 `train`。
- `franka3_banana_plate_non_holdout_success`: easy/train + hard/train 合并训练，test 仍为 easy/test。

推荐用途:

- easy 单任务训练: `franka3_banana_plate_easy_success` 的 `train` split。
- easy 测试评估: `franka3_banana_plate_easy_success` 的 `test` split。
- 合并训练: `franka3_banana_plate_non_holdout_success` 的 `train` split。

服务器上已构建结果:

| dataset | split | episode 数 | dataset size |
| --- | --- | ---: | ---: |
| `franka3_banana_plate_easy_success` | `train` | 150 | 471.66 MiB |
| `franka3_banana_plate_easy_success` | `test` | 10 | 471.66 MiB 总计 |
| `franka3_banana_plate_hard_success` | `train` | 47 | 140.90 MiB |
| `franka3_banana_plate_non_holdout_success` | `train` | 197 | 612.57 MiB |
| `franka3_banana_plate_non_holdout_success` | `test` | 10 | 612.57 MiB 总计 |

## 数据字段

每个 step 的主要字段:

- `observation/image`: RGB 图像，已按 OpenVLA-OFT 方式准备为 224 x 224。
- `observation/state`: proprio 状态，当前为 15 维。
- `action`: 7 维动作。
- `language_instruction`: `pick up the banana and place it into the plate`
- `is_first`, `is_last`, `is_terminal`: RLDS episode 标记。

当前约定:

- action 坐标系: `franka_base`
- action chunk 长度: 训练 dataloader 阶段按 OpenVLA-OFT 配置构造，目标长度为 16。
- 数据采集阶段相机约 30 Hz，action 约 10 Hz，Franka state / joint state 目标约 100 Hz。
- 训练导出时按 10 Hz 时间基准对齐。

## 在服务器上构建 RLDS

先进入服务器并加载环境:

```bash
ssh -p 11708 root@connect.westd.seetacloud.com
source /root/autodl-tmp/openvla-for-franka3/env.sh
```

构建 easy 数据集:

```bash
cd /root/autodl-tmp/openvla-for-franka3/datasets/openvla_oft_ready/rlds_dataset_builder
tfds build franka3_banana_plate_easy_success \
  --data_dir /root/autodl-tmp/openvla-for-franka3/datasets/rlds
```

构建 hard 数据集:

```bash
cd /root/autodl-tmp/openvla-for-franka3/datasets/openvla_oft_ready/rlds_dataset_builder
tfds build franka3_banana_plate_hard_success \
  --data_dir /root/autodl-tmp/openvla-for-franka3/datasets/rlds
```

构建合并训练数据集:

```bash
cd /root/autodl-tmp/openvla-for-franka3/datasets/openvla_oft_ready/rlds_dataset_builder
tfds build franka3_banana_plate_non_holdout_success \
  --data_dir /root/autodl-tmp/openvla-for-franka3/datasets/rlds
```

构建完成后，RLDS / TFDS 数据会放在:

```bash
/root/autodl-tmp/openvla-for-franka3/datasets/rlds
```

当前服务器上已经完成构建，不需要重复运行。重复构建时才需要执行上面的 `tfds build` 命令。

构建验证结果:

```text
franka3_banana_plate_easy_success: train=150, test=10
franka3_banana_plate_hard_success: train=47
franka3_banana_plate_non_holdout_success: train=197, test=10
action shape: (7,)
image shape: (224, 224, 3)
state/proprio shape: (15,)
instruction: pick up the banana and place it into the plate
```

服务器上的 OpenVLA-OFT 常量已经设置为:

```text
NUM_ACTIONS_CHUNK = 16
ACTION_DIM = 7
PROPRIO_DIM = 15
ACTION_PROPRIO_NORMALIZATION_TYPE = bounds_q99
```

## PyTorch 和 TensorFlow 的关系

OpenVLA-OFT 模型训练本身使用 PyTorch。

这里出现 TFDS / TensorFlow 相关工具，是因为 OpenVLA 系列通常使用 RLDS / TFDS 作为机器人数据集格式。也就是说:

- PyTorch: 模型训练和 LoRA 微调。
- TensorFlow / TFDS: 数据集格式构建、读取索引和 RLDS 管理。

如果后续训练脚本要求 RLDS / TFDS 数据，服务器上需要保留 TFDS 相关依赖；这不代表模型训练改成了 TensorFlow。

服务器环境当前验证结果:

```text
torch 2.11.0+cu128
CUDA 12.8
GPU: NVIDIA RTX PRO 6000 Blackwell Server Edition
tensorflow module 2.15.0
tensorflow_datasets 4.9.3
transformers OpenVLA-OFT fork
peft 0.11.1
dlimp installed
prismatic import ok
```

## 检查命令

查看拆分摘要:

```bash
cat /root/autodl-tmp/openvla-for-franka3/datasets/openvla_oft_ready/manifests/split_summary.json
```

统计各 split episode 数:

```bash
find /root/autodl-tmp/openvla-for-franka3/datasets/openvla_oft_ready/intermediate/easy_success/train -mindepth 1 -maxdepth 1 -type d | wc -l
find /root/autodl-tmp/openvla-for-franka3/datasets/openvla_oft_ready/intermediate/easy_success/test -mindepth 1 -maxdepth 1 -type d | wc -l
find /root/autodl-tmp/openvla-for-franka3/datasets/openvla_oft_ready/intermediate/hard_success/train -mindepth 1 -maxdepth 1 -type d | wc -l
```
