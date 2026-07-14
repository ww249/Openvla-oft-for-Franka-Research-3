# OpenVLA-OFT Franka3 服务器说明

本文档记录远程服务器上的 OpenVLA-OFT 环境、数据路径和检查命令。不要在文档里保存服务器密码。

## 服务器

SSH:

```bash
ssh -p 11708 root@connect.westd.seetacloud.com
```

数据盘:

```bash
/root/autodl-tmp
```

项目根目录:

```bash
/root/autodl-tmp/openvla-for-franka3
```

## 环境

环境路径:

```bash
/root/autodl-tmp/conda_envs/openvla-oft
```

每次登录后先执行:

```bash
source /root/autodl-tmp/openvla-for-franka3/env.sh
```

当前已验证:

```text
Python: 3.10
PyTorch: 2.11.0+cu128
CUDA: 12.8
GPU: NVIDIA RTX PRO 6000 Blackwell Server Edition
TensorFlow module: 2.15.0
tensorflow_datasets: 4.9.3
transformers: OpenVLA-OFT fork
peft: 0.11.1
dlimp: installed
```

说明:

- 模型训练使用 PyTorch。
- TensorFlow / TFDS / dlimp 用于 RLDS 数据管线。
- 当前安装的是 CPU TensorFlow，避免 TensorFlow 占用 GPU。
- PyTorch 没有按 OpenVLA-OFT 原始 `torch==2.2.0` 降级，因为 RTX PRO 6000 Blackwell 需要更新的 CUDA / PyTorch 支持。

## 代码位置

OpenVLA-OFT:

```bash
/root/autodl-tmp/openvla-for-franka3/openvla-oft
```

OpenVLA transformers fork:

```bash
/root/autodl-tmp/openvla-for-franka3/transformers-openvla-oft
```

dlimp fork:

```bash
/root/autodl-tmp/openvla-for-franka3/dlimp_openvla
```

## 数据位置

已上传并拆分好的中间数据:

```bash
/root/autodl-tmp/openvla-for-franka3/datasets/openvla_oft_ready
```

已构建好的 RLDS / TFDS:

```bash
/root/autodl-tmp/openvla-for-franka3/datasets/rlds
```

当前 RLDS 数据集:

```text
franka3_banana_plate_easy_success
franka3_banana_plate_hard_success
franka3_banana_plate_non_holdout_success
```

拆分:

```text
franka3_banana_plate_easy_success: train=150, test=10
franka3_banana_plate_hard_success: train=47
franka3_banana_plate_non_holdout_success: train=197, test=10
```

`easy/test` 的 10 条数据是保留测试集，不能放进训练。

## Franka3 常量

服务器上的 OpenVLA-OFT 已修改:

```bash
/root/autodl-tmp/openvla-for-franka3/openvla-oft/prismatic/vla/constants.py
```

Franka3 使用:

```text
NUM_ACTIONS_CHUNK = 16
ACTION_DIM = 7
PROPRIO_DIM = 15
ACTION_PROPRIO_NORMALIZATION_TYPE = bounds_q99
```

运行命令里的 dataset name 或 run args 要包含 `franka3` 或 `franka`，这样会选择 FRANKA3 常量。

## 检查命令

检查环境:

```bash
source /root/autodl-tmp/openvla-for-franka3/env.sh
cd /root/autodl-tmp/openvla-for-franka3/openvla-oft

python - franka3_banana_plate_non_holdout_success <<'PY'
import torch
print("torch", torch.__version__, torch.version.cuda, torch.cuda.is_available())
print("gpu", torch.cuda.get_device_name(0) if torch.cuda.is_available() else "no cuda")

import tensorflow as tf
import tensorflow_datasets as tfds
import dlimp
import transformers, peft
import prismatic
from prismatic.vla import constants

print("tensorflow", tf.__version__)
print("tfds", tfds.__version__)
print("transformers", transformers.__version__)
print("peft", peft.__version__)
print("constants", constants.NUM_ACTIONS_CHUNK, constants.ACTION_DIM, constants.PROPRIO_DIM)
PY
```

检查 RLDS:

```bash
source /root/autodl-tmp/openvla-for-franka3/env.sh

python - <<'PY'
import tensorflow_datasets as tfds
root = "/root/autodl-tmp/openvla-for-franka3/datasets/rlds"
for name in [
    "franka3_banana_plate_easy_success",
    "franka3_banana_plate_hard_success",
    "franka3_banana_plate_non_holdout_success",
]:
    builder = tfds.builder(name, data_dir=root)
    print(name, {k: int(v.num_examples) for k, v in builder.info.splits.items()})
PY
```

## 训练数据选择

easy 任务训练:

```text
data_root_dir = /root/autodl-tmp/openvla-for-franka3/datasets/rlds
dataset_name = franka3_banana_plate_easy_success
split = train
```

easy 测试:

```text
data_root_dir = /root/autodl-tmp/openvla-for-franka3/datasets/rlds
dataset_name = franka3_banana_plate_easy_success
split = test
```

easy + hard 合并训练:

```text
data_root_dir = /root/autodl-tmp/openvla-for-franka3/datasets/rlds
dataset_name = franka3_banana_plate_non_holdout_success
split = train
```

合并训练仍然不包含 easy/test 的 10 条保留测试数据。

## 日志

安装和构建日志:

```bash
/root/autodl-tmp/openvla-for-franka3/logs/install_torch.log
/root/autodl-tmp/openvla-for-franka3/logs/install_openvla_deps2.log
/root/autodl-tmp/openvla-for-franka3/logs/install_tf_dlimp2.log
/root/autodl-tmp/openvla-for-franka3/logs/tfds_build_franka3_v2.log
```
