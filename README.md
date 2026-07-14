# Franka Research 3 Data Collection

这是 Franka Research 3 真实机械臂数据采集仓库，用于采集单第三视角相机的 OpenVLA-OFT 微调数据。

远程仓库：

```text
git@github.com:ww249/Openvla-oft-for-Franka-Research-3.git
```

当前任务：

```text
pick up the banana and place it into the plate
```

当前数据规格：

```text
raw camera: 1280x720 rgb8, 30 Hz
state / joint / proprio: 100 Hz
action: 10 Hz
OpenVLA-OFT output: 10 Hz
image: 224x224 RGB, OpenVLA-OFT 风格 resize/crop
proprio: 15 维
action: 7 维
action_chunk: 16 x 7
action frame: Franka base / fr3_link0
```

## 文档入口

新电脑从零部署、交接维护：

```text
FRANKA_DATA_COLLECTION_DEPLOYMENT.md
```

日常采集操作：

```text
FRANKA_DATA_COLLECTION_RUNBOOK.md
```

模块级说明：

```text
safe_controls/README.md
robot_runtime/README.md
```

旧的控制总结、ROS2 计划、OpenVLA 数据方案和 Ubuntu 交接文档已经合并到上面两个主文档，根目录只保留当前可执行流程。

## 仓库结构

```text
safe_controls/
  C++ / libfranka 真实机械臂控制程序。
  包括键盘控制、夹爪控制、reset、状态 JSONL 写入。

ros2_ws/src/franka_data_collection/
  ROS2 Humble Python 包。
  包括相机发布、状态桥接、episode rosbag 录制、OpenVLA 转换、RLDS builder 导出。

scripts/
  一键启动采集和 Web UI 数据浏览工具。

datasets/
  数据目录，不提交到 git；当前 datasets/rosbags 是指向移动硬盘 WIN_DATA 的软链接。
```

## 快速启动采集

已经完成部署后：

```bash
cd ~/Codes/Franka
bash scripts/start_franka_collection.sh
```

它会打开 4 个终端：

```text
camera    /camera/image_raw + /camera/camera_info
bridge    /joint_states、/teleop/action_json、/franka/*_json
recorder  按 z/x/c/v 录制 episode
control   sudo 键盘控制真实机械臂
```

## Web UI

```bash
cd ~/Codes/Franka
python3 scripts/franka_data_browser.py
```

打开：

```text
http://127.0.0.1:7860
```

UI 支持查看 episode、校验数据、转换 OpenVLA 中间格式、查看 224x224 resize 结果、生成回放视频、删除 episode、导出 RLDS/TFDS builder。

## 不提交到 git 的内容

这些是本地生成内容或大文件数据，不应放入仓库：

```text
datasets/
franka/
build/
install/
log/
safe_controls/build/
ros2_ws/build/
ros2_ws/install/
ros2_ws/log/
```

`.gitignore` 已经排除这些目录。
ww@ONEWAY:~/Codes/Franka$ cd ~/Codes/Franka
  export FRANKA_VLA_SSH_PASSWORD='KCmoUOCHPYdC'
  sudo -v

  python3 robot_runtime/franka_vla_interactive.py \
    --remote-checkpoint easy50000 \
    --no-start-remote-server \
    --local-port 18778 \
    --record-root robot_runtime/test_runs/manual_cli


    ww@ONEWAY:~/Codes/Franka$ cd ~/Codes/Franka
  export FRANKA_VLA_SSH_PASSWORD='KCmoUOCHPYdC'
  sudo -v

  python3 robot_runtime/franka_vla_interactive.py \
    --remote-checkpoint easy50000 \
    --no-start-remote-server \
    --local-port 18778 \
    --max-velocity-trans 0.025 \
    --max-delta-trans 0.0025 \
    --record-root robot_runtime/test_runs/manual_cli




    cd ~/Codes/Franka
  export FRANKA_VLA_SSH_PASSWORD='KCmoUOCHPYdC'
  sudo -v

  python3 robot_runtime/franka_keyboard_vla_hybrid.py \
    --remote-checkpoint easy50000 \
    --local-port 18778 \
    --replan-steps 16 \
    --max-steps 120




能直接跑完ww@ONEWAY:~/Codes/Franka$ sudo -v

  python3 robot_runtime/franka_vla_breakpoint_recorder.py \
    --remote-checkpoint easy50000 \
    --local-port 18778 \
    --max-velocity-trans 0.010 \
    --max-delta-trans 0.0015 \
    --temporal-mode temporal_ensemble \
    --replan-steps 1 \
    --camera-warmup-seconds 3.0 \
    --max-steps 300




2026.7.19问题小记：
1. 需要等待相机加载，刚开始有曝光
2. 夹爪抖动，-0.2-0.2之间为hold
3. 在快要触及桌面和在盘子上方时手动停止再vla，模型是可以得到正确输出的
4. 设置机械臂末端执行器执行速度上限，每次移动小步，实现完整任务的成功
<!-- 5. 分阶段使用不同机械臂末端执行器速度，细粒度阶段(机械臂下移和盘子上方时)使用低速度，其他时间高速度 -->
6. 做了很多ui，测试阶段数据采集器，退出和重进vla模型预测结果对比
7. 某一时刻的动作由多步预测结果平滑求均值得到。
8. 记录全流程延时情况
