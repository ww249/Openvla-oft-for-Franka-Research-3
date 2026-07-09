# Franka 数据采集仓库部署与交接说明

本文面向一台新的 Ubuntu 电脑，目标是从零部署本仓库，并完成 Franka Research 3 的真实机械臂数据采集、数据检查、OpenVLA-OFT 中间格式转换、RLDS/TFDS builder 导出和 Web UI 回放查看。

远程仓库地址：

```text
git@github.com:ww249/Openvla-oft-for-Franka-Research-3.git
```

日常采集时可以只看：

```text
FRANKA_DATA_COLLECTION_RUNBOOK.md
```

本文更适合第一次部署、换电脑和交接维护。

## 1. 仓库功能概览

本仓库包含三层功能：

```text
safe_controls/
  直接通过 libfranka / FCI 控制真实 Franka 机械臂。
  负责键盘控制、夹爪控制、reset 到默认位姿、状态 JSONL 写入。

ros2_ws/src/franka_data_collection/
  ROS2 Humble Python 包。
  负责相机发布、状态 JSONL -> ROS topic 桥接、rosbag episode 录制、
  rosbag -> OpenVLA-OFT 中间格式转换、OpenVLA-OFT RLDS/TFDS builder 导出。

scripts/
  一键启动采集、Web UI 数据浏览、删除/校验/转换/导出辅助工具。
```

采集数据流：

```text
Franka FCI keyboard control
  -> datasets/live/franka_fci_state.jsonl
  -> state_jsonl_bridge
  -> /joint_states, /teleop/action_json, /franka/*_json

OpenCV camera /dev/video4
  -> /camera/image_raw, /camera/camera_info

episode_bag_recorder
  -> datasets/rosbags/<episode_id>/*.db3

convert_rosbag_to_openvla
  -> datasets/openvla_intermediate/<episode_id>/images/*.jpg + data.jsonl

export_openvla_rlds
  -> datasets/rlds/franka_banana_rlds/ TFDS builder package
```

## 2. 当前固定采集规格

任务指令：

```text
pick up the banana and place it into the plate
```

硬件默认：

```text
机器人: Franka Research 3
机器人 IP: 192.168.0.110
夹爪: Franka Hand
外置相机: /dev/video4
键盘 evdev: /dev/input/by-path/platform-i8042-serio-0-event-kbd
```

Raw ROS2 采集：

```text
/camera/image_raw        1280x720 rgb8, 30 Hz
/camera/camera_info      30 Hz
/joint_states            100 Hz
/franka/proprio_json     100 Hz
/franka/robot_state_json 100 Hz
/franka/ee_pose_json     100 Hz
/franka/gripper_state_json 100 Hz
/teleop/action_json      10 Hz
rosbag storage           sqlite3
```

OpenVLA-OFT 训练格式：

```text
target_hz: 10
image: 224x224 RGB JPEG
image resize: OpenVLA-OFT 风格
  raw image -> JPEG round-trip -> Lanczos resize -> 0.9 center crop -> 224x224
proprio: 15 维
action: 7 维
action_chunk: 16 x 7
action 坐标系: Franka base / fr3_link0
```

`proprio` 布局：

```text
[q1, q2, q3, q4, q5, q6, q7,
 ee_x, ee_y, ee_z,
 ee_qx, ee_qy, ee_qz, ee_qw,
 gripper_width]
```

`action` 布局：

```text
[dx, dy, dz, drx, dry, drz, gripper_action]
```

`gripper_action` 约定：

```text
1  = open
-1 = close / grasp
0  = no-op
```

## 3. 目录说明

建议只保留源码、脚本、配置和文档，不把采集数据和本地 build 产物放入仓库。

```text
.
├── FRANKA_DATA_COLLECTION_RUNBOOK.md          日常采集操作手册
├── FRANKA_DATA_COLLECTION_DEPLOYMENT.md       本文，新电脑部署和仓库交接
├── OpenVLA-OFT_Franka3_Data_Collection.md     OpenVLA-OFT 数据方案参考
├── safe_controls/                             C++ / libfranka 真实机械臂控制程序
│   ├── CMakeLists.txt
│   ├── config/franka_reset_default_q.txt      reset 默认关节位姿
│   └── src/
├── ros2_ws/src/franka_data_collection/         ROS2 Humble Python 包
│   ├── franka_data_collection/
│   │   ├── opencv_camera_publisher.py
│   │   ├── state_jsonl_bridge.py
│   │   ├── episode_bag_recorder.py
│   │   ├── convert_rosbag_to_openvla.py
│   │   └── export_openvla_rlds.py
│   ├── package.xml
│   └── setup.py
├── scripts/
│   ├── start_franka_collection.sh             一键打开 4 个采集终端
│   └── franka_data_browser.py                 Web UI 数据浏览、转换、删除、导出
├── datasets/                                  本地采集数据，不提交
├── franka/                                    第三方 libfranka 源码/构建，不提交
├── build/ install/ log/                       本地构建产物，不提交
└── ros2_ws/build/ ros2_ws/install/ ros2_ws/log/ ROS2 构建产物，不提交
```

## 4. 新电脑系统要求

推荐系统：

```text
Ubuntu 22.04
ROS2 Humble
Python 3.10
CMake >= 3.16
GCC/G++ 支持 C++17
```

建议安装基础工具：

```bash
sudo apt update
sudo apt install -y \
  build-essential \
  cmake \
  git \
  python3-pip \
  python3-colcon-common-extensions \
  python3-yaml \
  python3-opencv \
  python3-pil \
  ffmpeg \
  guvcview \
  gnome-terminal \
  v4l-utils \
  ros-humble-rqt-image-view \
  ros-humble-rqt-gui \
  ros-humble-rosbag2 \
  ros-humble-rosbag2-transport \
  ros-humble-rosbag2-py
```

如果 ROS2 Humble 还没有安装，需要先按 ROS2 Humble 官方流程安装。安装后确认：

```bash
source /opt/ros/humble/setup.bash
ros2 --version
```

## 5. 网络和 Franka Desk 配置

真实机械臂控制前必须确认：

```text
Franka Desk 已 Ready
FCI 已激活
急停按钮在手边
工作空间无障碍物
电脑与机器人在同一网络
机器人 IP 是 192.168.0.110，或已在脚本参数里修改
```

网络连通性检查：

```bash
ping 192.168.0.110
```

能 ping 通不代表 FCI 一定可用；Desk 必须 Ready 并启用 FCI。

## 6. 准备仓库

从远程仓库克隆：

```bash
mkdir -p ~/Codes
cd ~/Codes
git clone git@github.com:ww249/Openvla-oft-for-Franka-Research-3.git Franka
cd ~/Codes/Franka
```

如果是从当前电脑拷贝源码，保证不要拷贝这些本地目录：

```text
datasets/
build/
install/
log/
ros2_ws/build/
ros2_ws/install/
ros2_ws/log/
safe_controls/build/
franka/
```

`.gitignore` 已经排除了这些目录。

## 7. 准备 libfranka

`safe_controls` 依赖 libfranka。当前仓库默认从下面路径查找 libfranka 的 CMake config：

```text
franka/libfranka/build
```

因此新电脑需要在仓库根目录准备 libfranka：

```bash
cd ~/Codes/Franka
mkdir -p franka
cd franka
git clone --recursive https://github.com/frankaemika/libfranka.git
cd libfranka
mkdir -p build
cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
cmake --build . --parallel 4
```

如果你的 libfranka 已安装在系统路径，也可以构建 `safe_controls` 时指定：

```bash
cmake -S safe_controls -B safe_controls/build \
  -DFRANKA_BUILD_DIR=/path/to/libfranka/build
```

注意：libfranka 版本需要与机器人系统/FCI 兼容。如果控制时报版本不兼容，应优先检查 Franka Robot System 版本和 libfranka 版本匹配关系。

## 8. 编译 safe_controls

```bash
cd ~/Codes/Franka
cmake -S safe_controls -B safe_controls/build
cmake --build safe_controls/build --parallel 4
```

如果 CMake 找不到 Franka：

```bash
cmake -S safe_controls -B safe_controls/build \
  -DFRANKA_BUILD_DIR="$HOME/Codes/Franka/franka/libfranka/build"
cmake --build safe_controls/build --parallel 4
```

快速读状态测试：

```bash
cd ~/Codes/Franka
safe_controls/build/read_state_once 192.168.0.110
```

如果失败，先检查 Desk Ready、FCI、网络、libfranka 版本。

## 9. 编译 ROS2 包

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash

colcon --log-base ros2_ws/log build \
  --base-paths ros2_ws/src \
  --build-base ros2_ws/build \
  --install-base ros2_ws/install \
  --packages-select franka_data_collection \
  --symlink-install

source ros2_ws/install/setup.bash
```

确认 ROS2 命令存在：

```bash
ros2 run franka_data_collection opencv_camera_publisher --help
ros2 run franka_data_collection state_jsonl_bridge --help
ros2 run franka_data_collection episode_bag_recorder --help
ros2 run franka_data_collection convert_rosbag_to_openvla --help
ros2 run franka_data_collection export_openvla_rlds --help
```

## 10. 检查相机

默认外置相机是：

```text
/dev/video4
```

列出相机：

```bash
v4l2-ctl --list-devices
ls -l /dev/video*
```

直接看画面：

```bash
guvcview -d /dev/video4
```

启动 ROS2 相机节点：

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

ros2 run franka_data_collection opencv_camera_publisher \
  --camera 4 \
  --width 1280 \
  --height 720 \
  --fps 30 \
  --encoding rgb8
```

另一个终端检查频率：

```bash
source /opt/ros/humble/setup.bash
ros2 topic hz /camera/image_raw
```

期望接近：

```text
30 Hz
```

如果打不开相机：

```bash
fuser -v /dev/video4
pkill -f "opencv_camera_publisher" || true
```

## 11. 检查键盘 evdev

默认键盘输入设备：

```text
/dev/input/by-path/platform-i8042-serio-0-event-kbd
```

检查是否存在：

```bash
ls -l /dev/input/by-path/
```

如果新电脑键盘路径不同，启动控制程序时修改第五个参数，或运行一键脚本时设置：

```bash
INPUT_DEVICE=/dev/input/by-path/<your-keyboard-event> bash scripts/start_franka_collection.sh
```

真实键盘 evdev 读取通常需要 `sudo`，所以控制终端会要求输入 Linux 密码。

## 12. 一键启动采集

推荐采集时使用一键脚本，它会打开 4 个终端窗口：

```bash
cd ~/Codes/Franka
bash scripts/start_franka_collection.sh
```

默认参数：

```text
TASK="pick up the banana and place it into the plate"
ROBOT_HOST=192.168.0.110
CAMERA_INDEX=4
CAMERA_WIDTH=1280
CAMERA_HEIGHT=720
CAMERA_FPS=30
LINEAR_SPEED=0.045
WATCHDOG_MS=120
PAYLOAD_MASS=0.0
STATE_JSONL=datasets/live/franka_fci_state.jsonl
OUTPUT_DIR=datasets/rosbags
```

如果某台电脑相机是 `/dev/video0`：

```bash
CAMERA_INDEX=0 bash scripts/start_franka_collection.sh
```

如果机器人 IP 不同：

```bash
ROBOT_HOST=192.168.0.110 bash scripts/start_franka_collection.sh
```

四个终端用途：

```text
camera    发布 /camera/image_raw 和 /camera/camera_info
bridge    从 datasets/live/franka_fci_state.jsonl 发布 ROS2 状态/action topic
recorder  按 z/x/c/v 录制 episode
control   sudo 启动真实机械臂键盘控制
```

## 13. 手动启动四个终端

如果不想用一键脚本，可以手动启动。

终端 1：相机

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

ros2 run franka_data_collection opencv_camera_publisher \
  --camera 4 \
  --width 1280 \
  --height 720 \
  --fps 30 \
  --encoding rgb8
```

终端 2：状态桥接

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
mkdir -p datasets/live

ros2 run franka_data_collection state_jsonl_bridge \
  --state-jsonl datasets/live/franka_fci_state.jsonl \
  --publish-rate-hz 100 \
  --action-rate-hz 10
```

终端 3：episode 录制器

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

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

录制器按键：

```text
z  开始一条 episode
x  停止并标记成功
c  停止并标记失败
v  退出 recorder
```

终端 4：真实机械臂控制

```bash
cd ~/Codes/Franka
mkdir -p datasets/live

sudo safe_controls/build/keyboard_cartesian_velocity \
  192.168.0.110 \
  0.045 \
  120 \
  0.0 \
  /dev/input/by-path/platform-i8042-serio-0-event-kbd \
  datasets/live/franka_fci_state.jsonl
```

控制按键：

```text
w/s    -X / +X
a/d    -Y / +Y
r/f    +Z / -Z
j/l    绕夹爪自身 tool Z 轴旋转
[/]    夹爪关一点 / 开一点
h      夹爪 homing
g      抓取并保持
o      完全打开夹爪
t      安全上抬 5 cm
p      reset 到默认位姿后继续控制
space  停止运动
q      打开夹爪并退出
```

## 14. 每条 episode 的推荐流程

```text
1. 确认相机画面、桌面、物体、盘子位置。
2. 在 control 终端按 p，将机械臂 reset 到默认位姿。
3. 在 recorder 终端按 z 开始录制。
4. 在 control 终端完成任务。
5. 成功就回 recorder 按 x，失败就按 c。
6. 继续下一条前按 p reset。
```

不要在录制中途关闭 camera / bridge / control，否则 rosbag 会缺 topic 或缺 action。

## 15. Web UI 数据浏览

启动：

```bash
cd ~/Codes/Franka
python3 scripts/franka_data_browser.py
```

打开：

```text
http://127.0.0.1:7860
```

如果端口被占用：

```bash
python3 scripts/franka_data_browser.py --port 7861
```

或者关闭旧 UI：

```bash
pkill -f "scripts/franka_data_browser.py"
python3 scripts/franka_data_browser.py
```

UI 功能：

```text
查看 episode 列表、成功/失败、raw bag 时长和大小
查看每个 topic 的消息数和频率
一键转换当前 episode
一键校验当前 episode
查看 RLDS resize 后的 224x224 图像序列
生成并播放 replay.mp4
删除当前 episode
导出 RLDS/TFDS builder
查看 metadata 和 rosbag 日志
```

删除当前 episode 时，UI 会删除：

```text
datasets/rosbags/<episode_id>
datasets/rosbags/<episode_id>.rosbag.log
datasets/openvla_intermediate/<episode_id>
datasets/rosbags/episodes.jsonl 中对应记录
datasets/openvla_intermediate/episodes.jsonl 中对应记录
```

删除只需要确认浏览器弹窗，不需要输入 `DELETE`。

## 16. 转换为 OpenVLA-OFT 中间格式

转换全部 raw bags：

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

ros2 run franka_data_collection convert_rosbag_to_openvla \
  --input datasets/rosbags \
  --output-dir datasets/openvla_intermediate \
  --target-hz 10 \
  --action-chunk-size 16
```

转换最新一条：

```bash
latest="$(ls -td datasets/rosbags/20* | head -1)"
ros2 run franka_data_collection convert_rosbag_to_openvla \
  --input "$latest" \
  --output-dir datasets/openvla_intermediate \
  --target-hz 10 \
  --action-chunk-size 16
```

输出结构：

```text
datasets/openvla_intermediate/<episode_id>/
  images/000000.jpg
  images/000001.jpg
  data.jsonl
  metadata.json
```

检查第一条 step：

```bash
ep="$(ls -td datasets/openvla_intermediate/20* | head -1)"
head -1 "$ep/data.jsonl" | python3 -m json.tool
cat "$ep/metadata.json" | python3 -m json.tool
xdg-open "$ep/images/000000.jpg"
```

正常应满足：

```text
image_size = [224, 224]
image_resize = openvla-oft
proprio 长度 = 15
action 长度 = 7
action_chunk 长度 = 16
missing_action = 0 或非常少
missing_proprio = 0
```

## 17. 导出 RLDS/TFDS builder

导出 builder：

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

ros2 run franka_data_collection export_openvla_rlds \
  --input datasets/openvla_intermediate \
  --output-dir datasets/rlds \
  --dataset-name franka_banana_rlds
```

输出：

```text
datasets/rlds/franka_banana_rlds/
  __init__.py
  franka_banana_rlds_dataset_builder.py
  rlds_manifest.json
  README.md
```

`rlds_manifest.json` 会记录：

```text
num_episodes
num_steps
image_shape = [224, 224, 3]
proprio_shape = [15]
action_shape = [16, 7]
```

在训练服务器或 OpenVLA-OFT 环境中构建 TFDS：

```bash
cd datasets/rlds
tfds build franka_banana_rlds
```

当前采集机不一定安装 TensorFlow/TFDS；本仓库负责生成 TFDS builder 包，真正 `tfds build` 可在训练环境执行。

## 18. 数据质量检查清单

每批采集后至少检查：

```text
[ ] 每条 episode 有 8 个必录 topic
[ ] /camera/image_raw 接近 30 Hz
[ ] /joint_states 接近 100 Hz
[ ] /franka/proprio_json 接近 100 Hz
[ ] /teleop/action_json 接近 10 Hz
[ ] 转换后 image_size 是 [224, 224]
[ ] 转换后 image_resize 是 openvla-oft
[ ] proprio 是 15 维
[ ] action 是 7 维
[ ] action_chunk 是 16 x 7
[ ] done 只在最后一步为 true
[ ] success / failure 标记正确
[ ] 图像中夹爪、香蕉、盘子全程可见
[ ] gripper_action 方向一致：1=open，-1=close/grasp，0=no-op
[ ] action 没有异常大值
```

UI 的“校验当前”会自动检查大部分结构性问题。

## 19. 常见问题

相机打不开：

```bash
fuser -v /dev/video4
pkill -f "opencv_camera_publisher" || true
```

UI 启动时报端口占用：

```bash
pkill -f "scripts/franka_data_browser.py"
python3 scripts/franka_data_browser.py
```

录制器提示 topic 非法：

```text
不要把 /franka/robot_state_json 拆成 /franka/ 和 robot_state_json 两行。
每个 topic 必须是完整路径。
```

缺 action：

```text
确认 control 程序正在运行，并且最后一个参数是 datasets/live/franka_fci_state.jsonl。
确认 state_jsonl_bridge 正在运行，并且读取同一个 JSONL。
确认 /teleop/action_json 有消息。
```

夹爪 max_width 为 0 或按 g/o 异常：

```bash
safe_controls/build/gripper_homing 192.168.0.110
```

机械臂进入 Reflex：

```text
先停止控制程序。
确认工作空间安全。
Franka Desk 中恢复错误。
必要时重新运行控制程序。
如果频繁出现 joint_velocity_violation，降低速度或远离关节限位。
```

## 20. 快速验收命令

新电脑部署完成后，按顺序跑：

```bash
cd ~/Codes/Franka

safe_controls/build/read_state_once 192.168.0.110

source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

ros2 run franka_data_collection opencv_camera_publisher --help
ros2 run franka_data_collection state_jsonl_bridge --help
ros2 run franka_data_collection episode_bag_recorder --help
ros2 run franka_data_collection convert_rosbag_to_openvla --help
ros2 run franka_data_collection export_openvla_rlds --help

python3 scripts/franka_data_browser.py --port 7861
```

如果这些命令都能正常运行，再开始真实采集。
