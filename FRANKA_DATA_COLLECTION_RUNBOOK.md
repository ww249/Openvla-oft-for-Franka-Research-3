# Franka 数据采集操作手册

这套流程使用 `safe_controls` 直接控制真实机械臂，ROS2 只负责发布相机、桥接状态/动作、录制 rosbag。

如果是在一台新电脑上从零部署，先看仓库级部署文档：

```text
FRANKA_DATA_COLLECTION_DEPLOYMENT.md
```


## 开始前检查

确认以下条件满足：

- Franka Desk 已经 Ready，并且 FCI 已激活。
- 机械臂工作空间内没有障碍物。
- 急停按钮在手边，随时可按。
- 外置 RGB 相机是 `/dev/video4`。

如果之前开过相机节点，先关掉旧进程，避免占用 `/dev/video4`：

```bash
pkill -f "opencv_camera_publisher" || true
```

可选的快速检查：

```bash
cd ~/Codes/Franka
safe_controls/build/read_state_once 192.168.0.110
python3 robot_runtime/camera_probe.py --devices 4 --width 1280 --height 720 --warmup 2 --save-dir captures_probe_external
```

## OpenVLA-OFT 采集目标

当前采集目标是后续用于 OpenVLA-OFT 微调：

```text
单第三视角 RGB 图像 224x224 + 语言指令 + proprio -> action chunk
```

第一版数据格式固定为：

```text
原始采集:  /camera/image_raw，1280x720，30 Hz，rgb8
proprio:   15 维 [q1..q7, ee_x, ee_y, ee_z, ee_qx, ee_qy, ee_qz, ee_qw, gripper_width]
action:    7 维 [dx, dy, dz, drx, dry, drz, gripper_action]，坐标系为 Franka base / fr3_link0
训练导出:  转换阶段下采样到 10 Hz，action_chunk 长度 16，每个元素都是 7 维 action
语言指令:  每条 episode 的 --task
```

采集时 rosbag 里记录的是控制程序真实发出的笛卡尔速度命令：

```text
/teleop/action_json: [vx, vy, vz, wx, wy, wz, gripper_action]，坐标系为 Franka base / fr3_link0
```

后处理转换时会自动把速度命令按图像 step 时间积分成 OpenVLA 训练用的 delta action：

```text
[dx, dy, dz, drx, dry, drz, gripper_action]
```

`gripper_action` 约定必须全程一致：

```text
1  = open
-1 = close / grasp
0  = no-op
```

每条 episode 都会保存：

```text
datasets/rosbags/<episode_id>/
  metadata.yaml   rosbag2 自动元数据
  metadata.json   任务、相机、成功标记、topic 摘要
  *.db3           rosbag 数据
```

## 当前数据采集参数总表

### 任务与目录

```text
任务指令: pick up the banana and place it into the plate
机器人: Franka Research 3
机器人 IP: 192.168.0.110
相机设备: /dev/video4
raw bag 输出: datasets/rosbags
实时状态 JSONL: datasets/live/franka_fci_state.jsonl
OpenVLA 中间格式输出: datasets/openvla_intermediate
RLDS/TFDS builder 输出: datasets/rlds/franka_banana_rlds
```

### Raw ROS2 采集参数

```text
相机 topic: /camera/image_raw
相机信息 topic: /camera/camera_info
相机 raw 分辨率: 1280 x 720
训练/导出图像分辨率: 224 x 224
相机编码: rgb8
相机 ROS 发布频率: 30 Hz
相机底层 fourcc: 不强制；节点会打印 driver_fps 和 ros_publish_fps

Franka state / joint state / proprio 原始采样频率: 100 Hz
Action 原始采样频率: 10 Hz
状态 JSONL 写入频率: 100 Hz
state_jsonl_bridge ROS 状态发布频率: 100 Hz
state_jsonl_bridge ROS action 发布频率: 10 Hz
rosbag storage: sqlite3
```

必录 topic：

```text
/camera/image_raw
/camera/camera_info
/joint_states
/teleop/action_json
/franka/ee_pose_json
/franka/proprio_json
/franka/robot_state_json
/franka/gripper_state_json
```

### OpenVLA 中间格式参数

```text
转换输入: datasets/rosbags
转换输出: datasets/openvla_intermediate
转换目标频率: 10 Hz
转换输出图像: 224 x 224 RGB JPEG
图像预处理: OpenVLA-OFT 风格，JPEG round-trip -> Lanczos resize -> 0.9 center crop -> 224x224
action 维度: 7
proprio 维度: 15
action_chunk 长度: 16
action_chunk 形状: 16 x 7
gripper_action: 1=open, -1=close/grasp, 0=no-op
```

`proprio`：

```text
[q1, q2, q3, q4, q5, q6, q7, ee_x, ee_y, ee_z, ee_qx, ee_qy, ee_qz, ee_qw, gripper_width]
```

`action`：

```text
[dx, dy, dz, drx, dry, drz, gripper_action]
坐标系: Franka base / fr3_link0
```

### RLDS/TFDS 导出参数

```text
dataset_name: franka_banana_rlds
builder 目录: datasets/rlds/franka_banana_rlds
observation.image: 224 x 224 RGB 图像，来自 OpenVLA-OFT 风格 resize/crop
observation.state/proprio: 15 维
action: 16 x 7 action chunk
action_single: 当前 7 维 action
language instruction: pick up the banana and place it into the plate
```

### 机械臂控制参数

```text
控制程序: safe_controls/build/keyboard_cartesian_velocity
线速度命令参数: 0.045 m/s
最大允许线速度参数: 0.15 m/s
线加速度 ramp limit: 0.35 m/s^2
夹爪绕 tool Z 旋转角速度: 0.20 rad/s
角加速度 ramp limit: 0.7 rad/s^2
夹物后速度缩放: 1.0
无按键 watchdog: 120 ms
payload mass 参数: 0.0 kg
安全上抬距离: 0.05 m
安全上抬速度: 0.025 m/s
```

夹爪参数：

```text
夹爪单步开合: 0.005 m
夹爪 move 速度: 0.04 m/s
grasp target width: 0.0 m
grasp speed: 0.04 m/s
grasp force: 30 N
grasp 成功宽度阈值: final width > 0.01 m
```

reset 参数：

```text
默认位姿文件: safe_controls/config/franka_reset_default_q.txt
reset 最大关节变化量: 2.5 rad
reset 最大关节速度: 0.22 rad/s
reset 最短时长: 3.0 s
reset 最长时长: 30.0 s
```

如果想直接查看外置相机原始画面，可以运行：

```bash
guvcview -d /dev/video4
```

## 终端 1：启动相机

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

如果需要检查相机帧率，在另一个终端运行：

```bash
source /opt/ros/humble/setup.bash
ros2 topic hz /camera/image_raw
```

期望 ROS topic 发布帧率约为 `30 Hz`。后续转换 OpenVLA/RLDS 时会下采样到 `10 Hz`。

## 终端 2：启动状态桥接

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
mkdir -p datasets/live

ros2 run franka_data_collection state_jsonl_bridge \
  --state-jsonl datasets/live/franka_fci_state.jsonl
```

这个节点会发布：

```text
/joint_states
/teleop/action_json
/franka/ee_pose_json
/franka/proprio_json
/franka/robot_state_json
/franka/gripper_state_json
```

其中 OpenVLA-OFT 训练最直接使用：

```text
/camera/image_raw        第三视角 RGB 图像
/teleop/action_json      7 维动作 [vx, vy, vz, wx, wy, wz, gripper_action]
/franka/proprio_json     15 维 proprio [q1..q7, ee_x, ee_y, ee_z, ee_qx, ee_qy, ee_qz, ee_qw, gripper_width]
```

`gripper_action` 约定为：

```text
1  = open
-1 = close / grasp
0  = no-op
```

## 终端 3：启动 episode 录制器

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

ros2 run franka_data_collection episode_bag_recorder \
  --task "pick up the banana and place it into the plate" \
  --output-dir datasets/rosbags \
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
z  开始录制一条新的 episode
x  停止当前 episode，并标记为成功
c  停止当前 episode，并标记为失败
v  退出录制器
```

## 终端 4：启动机械臂控制

使用下面这个命令可以读取真实键盘按下/松开事件，控制更稳定：
如果夹爪g o有问题，按h，恢复夹爪状态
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

控制程序现在不会要求输入 `Y`，启动后会直接进入键盘控制。启动前必须先确认工作空间安全、急停可触达。

机械臂控制按键：

```text
w/s    -X / +X
a/d    -Y / +Y
r/f    +Z / -Z
j/l    绕夹爪自身 tool Z 轴旋转
[/]    夹爪关一点 / 开一点
h      夹爪 homing；当 max_width 为 0 或无效时先按这个
g      抓取并保持
o      完全打开夹爪
t      安全上抬 5 cm
p      停止当前控制，重置到默认位姿，然后继续键盘控制
space  停止笛卡尔运动
q      打开夹爪并退出
```

当前夹爪旋转速度是 `0.20 rad/s`。夹住物体后，末端平移和旋转速度不会再自动变慢。

## 每条数据前：重置到默认位姿

默认 reset 位姿已经保存到：

```text
safe_controls/config/franka_reset_default_q.txt
```

当前默认关节角是：

```text
[2.217270, -0.005859, 0.030207, -2.471940, 0.000246, 2.462540, -0.070429]
```

执行 reset 有两种方式。

方式 1：在机械臂控制程序里按 `p`。程序会先平滑停止当前笛卡尔控制，然后重置到默认位姿，重置完成后自动继续键盘控制，不需要重新启动终端 4。

方式 2：单独运行 reset 程序。此时必须先退出终端 4 的键盘控制程序，确保没有其它 FCI 控制循环在运行。然后运行：

```bash
cd ~/Codes/Franka

safe_controls/build/reset_to_default_pose \
  192.168.0.110 \
  safe_controls/config/franka_reset_default_q.txt
```

程序会显示当前状态、目标关节角、最大关节变化量和预计运动时间。确认安全后输入 `Y`。

如果以后要把新的当前姿态设置为默认 reset 位姿，先把机械臂手动移动到目标姿态，然后运行：

```bash
cd ~/Codes/Franka

safe_controls/build/read_state_once 192.168.0.110
```

把输出里的 `q: [...]` 七个数写入：

```text
safe_controls/config/franka_reset_default_q.txt
```

文件里只需要七个数字，用空格分隔。

## 正常采集流程

1. 打开终端 1，启动相机。
2. 打开终端 2，启动状态桥接。
3. 打开终端 3，启动录制器。
4. 每条 episode 开始前，如果机械臂不在默认位姿，先运行 `reset_to_default_pose`，或者在上一次控制程序里按 `p` 重置。
5. 打开终端 4，启动机械臂控制。
6. 在终端 3 按 `z` 开始录制。
7. 在终端 4 控制机械臂完成任务。
8. 回到终端 3，按 `x` 标记成功，或按 `c` 标记失败。
9. 在终端 4 按 `p` 重置到默认位姿并继续控制，或者按 `q` 退出键盘控制。
10. 如果要继续采下一条 episode，确认机械臂已回到默认位姿，然后重复第 5 步开始。

## 检查最新录制结果

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash

latest="$(ls -td datasets/rosbags/20* | head -1)"
echo "$latest"
ros2 bag info "$latest"
tail -1 datasets/rosbags/episodes.jsonl
```

一条完整的 bag 应该包含这些 topic：

```text
/camera/image_raw
/camera/camera_info
/joint_states
/teleop/action_json
/franka/ee_pose_json
/franka/proprio_json
/franka/robot_state_json
/franka/gripper_state_json
```

关键 topic 说明：

```text
/camera/image_raw          RGB 图像
/camera/camera_info        相机尺寸/时间戳信息
/joint_states              7 个关节角和速度
/teleop/action_json        真实控制动作，7 维
/franka/ee_pose_json       末端位置 + 四元数
/franka/proprio_json       OpenVLA 直接使用的 15 维 proprio
/franka/robot_state_json   原始 Franka 状态，含 q/dq/O_T_EE
/franka/gripper_state_json 夹爪宽度、grasp 状态、carry 状态
```

## 回放查看录制数据

`ros2 bag play` 默认播完一次就结束。如果要反复看同一条 episode，加 `--loop`。

终端 1：循环播放某条 bag：

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

ros2 bag play --loop datasets/rosbags/20260707_173751_pick_up_the_block
```

如果要播放最新一条：

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

latest="$(ls -td datasets/rosbags/20* | head -1)"
echo "$latest"
ros2 bag play --loop "$latest"
```

终端 2：查看视频画面：

```bash
source /opt/ros/humble/setup.bash
ros2 run rqt_image_view rqt_image_view /camera/image_raw
```

如果 `rqt_image_view` 没有直接打开，也可以启动通用 rqt：

```bash
source /opt/ros/humble/setup.bash
ros2 run rqt_gui rqt_gui
```

然后在界面里选择：

```text
Plugins -> Visualization -> Image View
```

再选择 `/camera/image_raw`。

终端 3：查看动作、proprio、末端位姿和夹爪状态：

```bash
source /opt/ros/humble/setup.bash

ros2 topic echo /teleop/action_json
```

```bash
ros2 topic echo /franka/proprio_json
```

```bash
ros2 topic echo /franka/ee_pose_json
```

```bash
ros2 topic echo /franka/gripper_state_json
```

```bash
ros2 topic echo /joint_states
```

如果输出太快，可以只看一条：

```bash
ros2 topic echo --once /teleop/action_json
ros2 topic echo --once /franka/proprio_json
ros2 topic echo --once /franka/gripper_state_json
```

也可以检查回放时的 topic 频率：

```bash
ros2 topic hz /camera/image_raw
ros2 topic hz /teleop/action_json
ros2 topic hz /franka/proprio_json
```

推荐重点看：

```text
/camera/image_raw      画面里夹爪、物体、目标区域是否完整
/teleop/action_json    action 是否有 7 维，gripper_action 是否符合 1/-1/0 约定
/franka/proprio_json   proprio 是否有 15 维
/franka/gripper_state_json  抓取时 width/is_grasped/carrying_object 是否合理
```

## 转换为 OpenVLA-OFT 中间格式

采集完成后，运行：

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

输出结构：

```text
datasets/openvla_intermediate/
  20260707_153012_pick_up_the_block/
    images/
      000000.jpg
      000001.jpg
    data.jsonl
    metadata.json
  episodes.jsonl
```

`data.jsonl` 每一行是一个训练 step：

```text
image_t(224x224) + proprio_t + instruction -> action_t
```

转换器会把控制程序记录的笛卡尔速度命令积分成每个图像 step 的 delta pose：

```text
action = [dx, dy, dz, drx, dry, drz, gripper_action]  # Franka base / fr3_link0
action_chunk = [action_t, action_t+1, ..., action_t+15]
```

注意：raw bag 按 30Hz 录制，转换器默认用 `--target-hz 10` 下采样，所以 `data.jsonl` 和后续 RLDS/TFDS 数据按 10Hz 训练节奏组织。

同时保留调试字段：

```text
cartesian_velocity_command = [vx, vy, vz, wx, wy, wz]  # Franka base / fr3_link0
```

字段包含：

```text
step_id
timestamp
image_path
instruction
proprio      15 维
action       7 维
action_chunk 16 x 7
done
success
q / dq / ee_pose / gripper_state  调试用附加字段
```

如果只想转换最新一条：

```bash
latest="$(ls -td datasets/rosbags/20* | head -1)"
ros2 run franka_data_collection convert_rosbag_to_openvla \
  --input "$latest" \
  --output-dir datasets/openvla_intermediate \
  --target-hz 10 \
  --action-chunk-size 16
```

转换完成后检查最新输出：

```bash
latest_openvla="$(ls -td datasets/openvla_intermediate/20* | head -1)"
echo "$latest_openvla"
cat "$latest_openvla/metadata.json" | head -80
python3 - <<'PY'
import json
from pathlib import Path
p = Path("datasets/openvla_intermediate")
ep = sorted([x for x in p.iterdir() if x.is_dir()])[-1]
lines = (ep / "data.jsonl").read_text().splitlines()
first = json.loads(lines[0])
last = json.loads(lines[-1])
print("episode:", ep.name)
print("steps:", len(lines))
print("proprio_len:", len(first["proprio"]))
print("action_len:", len(first["action"]))
print("done_first:", first["done"])
print("done_last:", last["done"])
print("first_image:", first["image_path"])
print("first_action:", first["action"])
PY
```

正常结果应该满足：

```text
steps > 0
proprio_len = 15
action_len = 7
done_first = False
done_last = True
```

如果 `metadata.json` 里 `skipped.missing_action` 很大，说明控制日志和相机对齐不好，或者控制程序没有正常写入 `datasets/live/franka_fci_state.jsonl`。

如果 `skipped.missing_proprio` 大于 0，说明 `/franka/proprio_json` 没录到，或者状态桥接没有正常运行。转换器会尽量从 `/franka/robot_state_json` 和 `/franka/gripper_state_json` 兜底合成 proprio，但新采集数据仍然应该直接录到 `/franka/proprio_json`。

## 查看转换后的 OpenVLA 数据

转换完成后，可以直接查看图片、JSONL 和生成预览视频。

查看一条转换后的 metadata 和第一步数据：

```bash
cd ~/Codes/Franka

ep=datasets/openvla_intermediate/20260707_173751_pick_up_the_block

cat "$ep/metadata.json"
head -1 "$ep/data.jsonl" | python3 -m json.tool
```

打开第一张图：

```bash
xdg-open "$ep/images/000000.jpg"
```

生成 10Hz 预览视频：

```bash
ffmpeg -y -framerate 10 \
  -i "$ep/images/%06d.jpg" \
  -c:v libx264 \
  -pix_fmt yuv420p \
  "$ep/replay.mp4"

xdg-open "$ep/replay.mp4"
```

## 导出 OpenVLA-OFT RLDS/TFDS Builder

先确保已经生成 OpenVLA 中间格式：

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

然后导出 RLDS/TFDS builder：

```bash
ros2 run franka_data_collection export_openvla_rlds \
  --input datasets/openvla_intermediate \
  --output-dir datasets/rlds \
  --dataset-name franka_banana_rlds
```

输出目录：

```text
datasets/rlds/franka_banana_rlds/
  franka_banana_rlds_dataset_builder.py
  rlds_manifest.json
  README.md
```

在安装了 `tensorflow_datasets` 的训练环境中构建 TFDS/RLDS：

```bash
cd datasets/rlds
tfds build franka_banana_rlds
```

当前采集机没有安装 TensorFlow/TFDS，所以这里先生成 builder 包；训练服务器或 OpenVLA-OFT 环境里再运行 `tfds build`。

如果要给最新转换的 episode 生成视频：

```bash
cd ~/Codes/Franka

ep="$(ls -td datasets/openvla_intermediate/20* | head -1)"
echo "$ep"

ffmpeg -y -framerate 10 \
  -i "$ep/images/%06d.jpg" \
  -c:v libx264 \
  -pix_fmt yuv420p \
  "$ep/replay.mp4"

xdg-open "$ep/replay.mp4"
```

## 使用数据浏览 UI

如果不想在多个终端里手动运行 `ros2 bag info`、`rqt_image_view`、`topic echo` 和 `ffmpeg`，可以启动本地 Web UI：

```bash
cd ~/Codes/Franka
python3 scripts/franka_data_browser.py
```

终端会显示：

```text
Franka data browser: http://127.0.0.1:7860
```

然后用浏览器打开：

```text
http://127.0.0.1:7860
```

UI 支持：

```text
左侧选择 episode
查看 success / failure 标记
查看 raw bag 时长、大小、图像帧数
查看每个 topic 的消息数、频率、类型
查看 metadata.json 和 rosbag 日志
一键转换当前 episode 为 OpenVLA 中间格式
校验 topic、频率、action/proprio 维度、action_chunk 长度和缺失帧比例
查看每个 step 的 image / action / proprio / gripper_state
拖动滑条逐帧看图像
点击播放按 10Hz 浏览转换后的 224x224 RLDS resize 图像序列
一键生成 replay.mp4
在页面内播放 replay.mp4
删除当前 episode 的 raw bag、rosbag 日志、转换结果和 manifest 记录
一键导出 RLDS/TFDS builder 包
```

注意：

```text
UI 只读取 datasets/rosbags 和 datasets/openvla_intermediate
点击“转换当前”会调用 convert_rosbag_to_openvla
点击“生成视频”会调用 ffmpeg
点击“导出RLDS”会调用 export_openvla_rlds 生成 datasets/rlds/franka_banana_rlds
点击“删除当前”后确认浏览器弹窗即可删除
如果端口 7860 被占用，可以换端口：
```

```bash
python3 scripts/franka_data_browser.py --port 7861
```

## OpenVLA 实机测试命令

下面这组命令用于运行已经训练好的 OpenVLA-OFT 策略控制真实 Franka。运行前确认 Franka Desk Ready、FCI active、工作空间清空、急停可触达。

### 手动控制中途切到 VLA

如果想保留原来的 `w/a/s/d/r/f/g/o/p` 等键盘控制，并在某个中间状态让 VLA 接管，使用混合启动器：

```bash
cd ~/Codes/Franka
export FRANKA_VLA_SSH_PASSWORD='KCmoUOCHPYdC'
sudo -v

python3 robot_runtime/franka_keyboard_vla_hybrid.py \
  --remote-checkpoint easy50000 \
  --local-port 18778 \
  --max-delta-trans 0.0045 \
  --action-scale 1.0 \
  --temporal-mode temporal_ensemble \
  --replan-steps 1 \
  --camera-warmup-seconds 3.0 \
  --executor-max-runtime 1200 \
  --max-steps 120
```

操作方式：

```text
手动模式：
  w/s  -X/+X      a/d  -Y/+Y      r/f  +Z/-Z
  j/l  旋转夹爪    g    抓取       o    打开夹爪
  p    恢复默认位姿
  v    从当前位置切到 VLA 接管
  q    退出

VLA 模式：
  q    停止 VLA；停止后会自动回到手动模式
```

这条路径不会在按 `v` 时打开夹爪；它会保留当前夹爪状态，把当前相机画面和 proprio 发给服务器策略。

`--temporal-mode temporal_ensemble` 会把多个历史 action chunk 对当前 step 的预测做指数加权平均，减少单个 chunk 下移动作过冲。当前 `control_hz=10`、`--replan-steps 1`，所以每 `0.1 s` 重新拍图、读取状态并请求一次模型。`--camera-warmup-seconds 3.0` 会在 VLA 接管后先打开相机预热约 3 秒，避免刚打开时曝光不稳定的画面直接送入模型。若要专门验证完整 chunk 后半段是否包含 stop / close / lift / open，可以临时改成：

夹爪不再使用状态防抖、锁定或连续确认。模型 gripper 输出经过基本正负号映射后直接发给底层执行器：正数打开，负数抓取，0 保持；控制层不会因为之前夹住过而拦截后续打开动作。

```bash
--temporal-mode open_loop \
--replan-steps 16
```

### 终端交互运行

下面是与采集/训练时间尺度对齐的版本，带测试记录保存。采集时末端线速度约 `0.045 m/s`，OpenVLA action 是 10 Hz 下的单步 delta，所以这里使用 `0.0045 m/step` 和 `0.045 m/s`：

```bash
cd ~/Codes/Franka
export FRANKA_VLA_SSH_PASSWORD='KCmoUOCHPYdC'
sudo -v

python3 robot_runtime/franka_vla_interactive.py \
  --remote-checkpoint easy50000 \
  --no-start-remote-server \
  --local-port 18778 \
  --max-delta-trans 0.0045 \
  --action-scale 1.0 \
  --temporal-mode temporal_ensemble \
  --replan-steps 1 \
  --camera-warmup-seconds 3.0 \
  --executor-max-runtime 1200 \
  --record-root robot_runtime/test_runs/manual_cli
```

进入菜单后输入：

```text
r  恢复默认位姿
s  开始 VLA
q  停止/退出
```

测试记录保存到：

```text
robot_runtime/test_runs/manual_cli
```

如果需要低速安全调试，可以临时改成下面两个参数。但这会截断模型输出的单步位移，轨迹长度和时序不再与训练数据完全一致，不能用来判断模型真实效果：

```bash
--max-velocity-trans 0.025 \
--max-delta-trans 0.0025
```

测试记录默认保存每个 10 Hz 控制步的相机图、策略输入图、proprio、action delta、velocity command 和 action chunk。若任务异常退出，会额外写入 `end_status.json`，说明退出原因和最后成功发送命令的 step。

### Web UI 运行

Web UI 支持按钮执行 `r/s/q`，并可以选择是否保存测试记录、回放每帧图像和 action chunk、删除历史记录：

```bash
cd ~/Codes/Franka
export FRANKA_VLA_SSH_PASSWORD='KCmoUOCHPYdC'
sudo -v

python3 robot_runtime/franka_vla_web_ui.py
```

浏览器打开：

```text
http://127.0.0.1:8088
```

UI 操作顺序：

```text
1. 勾选或取消 “保存本次测试记录”
2. 点击 “启动连接”
3. 点击 “r 恢复默认位姿”
4. 点击 “开始录制 / 开始 VLA”
5. 点击 “结束录制 / 停止 VLA”
```

UI 测试记录默认保存到：

```text
robot_runtime/test_runs/web_ui
```

每条记录包含：

```text
frames/              原始相机图和发给策略的 224x224 图
observations.jsonl   每次请求策略时的图像路径和 proprio
chunks.jsonl         每次策略返回的 raw/processed 16x7 action chunk
steps.jsonl          每个执行 step 的 action、velocity、chunk_id
gripper_events.jsonl 夹爪 close 或 open/hold/close 状态变化时的完整模型输入输出和机器人状态
manifest.json        本次测试参数
```

### VLA 分阶段诊断采集器

如果只想看“主动退出 VLA 前的预测/预计执行动作”和“再次启用 VLA 后的预测/预计执行动作”有什么区别，直接用断点测试录制器：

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
  --max-steps 120
```

操作流程：

```text
1. 程序启动后进入手动控制模式。
2. 手动移动到你想测试的位置，按 v 进入 VLA。
3. 在你想设置断点的位置，按 q 退出 VLA。
4. 手动调整到下一个关键状态，再按 v 重新进入 VLA。
5. 可以重复 3/4 多次。
6. 全部结束后，在手动模式按 q，程序会自动生成断点对比报告。
```

报告位置类似：

```text
robot_runtime/test_runs/breakpoint_sessions/YYYYMMDD_HHMMSS/summary.md
robot_runtime/test_runs/breakpoint_sessions/YYYYMMDD_HHMMSS/reports/breakpoint_*.md
robot_runtime/test_runs/breakpoint_sessions/YYYYMMDD_HHMMSS/reports/breakpoint_*.html
```

每段 VLA run 还会保存完整请求/响应记录：

```text
robot_runtime/test_runs/breakpoint_sessions/YYYYMMDD_HHMMSS/runs/*/policy_calls.jsonl
robot_runtime/test_runs/breakpoint_sessions/YYYYMMDD_HHMMSS/runs/*/gripper_events.jsonl
robot_runtime/test_runs/breakpoint_sessions/YYYYMMDD_HHMMSS/runs/*/latency.jsonl
```

`policy_calls.jsonl` 每行对应一次模型推理，包含：

```text
request:
  camera_frame / policy_frame
  image_shape / policy_image_shape
  prompt / unnorm_key / center_crop
  proprio / ee_xyz / gripper_width

response:
  raw_chunk
  processed_chunk
  chunk_summary
```

`gripper_events.jsonl` 专门用于排查夹爪抖动。每当执行命令为 `close`，或夹爪命令在 `hold/open/close` 之间发生切换时，会记录一行，包含：

```text
event
previous_gripper_command
gripper_command
planned_action_delta
action_delta
velocity_command
proprio / ee_xyz / gripper_width
model_input
model_output
camera_frame / policy_frame
```

`latency.jsonl` 每个控制 step 一行，记录：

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

`end_status.json` 里还会保存 `latency_summary`，包括每个环节的 mean / p50 / p95 / max。

当前只使用统一速度比例 `--action-scale`。不再根据下移、释放前等阶段自动切换速度。

其中 `breakpoint_*.html` 是可视化报告，浏览器打开后会左右并排显示：

```text
退出 VLA 前：
  输入图像 policy_frame
  输入 proprio / ee_xyz / gripper_width
  模型 raw0 / processed0
  最后实际执行 action
  如果不退出，下一步预计执行 action

重新启用 VLA 后：
  输入图像 policy_frame
  输入 proprio / ee_xyz / gripper_width
  第一个模型 raw action
  第一个 processed action
  第一实际执行 action

差异：
  action L1
  xyz 位移差异
  gripper 是否从 hold / close / open 变化
```

打开最新可视化报告示例：

```bash
latest_session="$(ls -td robot_runtime/test_runs/breakpoint_sessions/* | head -1)"
xdg-open "$latest_session"/reports/*.html
```

如果需要手动指定两条历史 run 对比，再用：

```bash
python3 robot_runtime/franka_vla_breakpoint_compare.py --list

python3 robot_runtime/franka_vla_breakpoint_compare.py \
  --before 20260714_154543_easy50000 \
  --after 20260714_154717_easy50000 \
  --output robot_runtime/test_runs/breakpoint_compare.md
```

这样可以定位全自动失败和分阶段成功的差异是在：

```text
视觉状态不同
proprio / 末端位置不同
模型 action chunk 不同
控制层 post-process 后动作不同
某阶段 close / lift / open 没有触发
动作持续重复导致过冲
```

如果 VLA 退出后看到 `communication_constraints_violation` 或 `robot_mode: Reflex`，先恢复错误状态：

```bash
cd ~/Codes/Franka
sudo safe_controls/build/recover_errors 192.168.0.110
```

新版本的 VLA policy 控制器在 libfranka control error 后会自动尝试 recovery；hybrid 重新进入手动模式时如果发现 robot errors，也会先调用 `recover_errors` 再重试。

## OpenVLA 数据质量检查

每采完一批数据，至少检查下面这些项：

```text
[ ] rosbag 每条 episode 都包含 8 个必录 topic
[ ] /camera/image_raw 原始采集平均帧率接近 30 Hz
[ ] 转换后的训练图像为 224 x 224
[ ] metadata.json 中 image_resize 为 openvla-oft
[ ] /joint_states、/franka/proprio_json 原始采样频率接近 100 Hz
[ ] /teleop/action_json 原始采样频率接近 10 Hz
[ ] 图像里夹爪、物体、目标区域全程不出画
[ ] metadata.json 的 success 标记正确
[ ] 转换后 data.jsonl 的 step 数大于 0
[ ] proprio 是 15 维
[ ] action 是 7 维
[ ] action_chunk 是 16 x 7
[ ] gripper_action 方向一致：1=open，-1=close
[ ] done 只在最后一步为 True
[ ] action 没有异常大值
```

第一批建议先采 `30-50` 条成功轨迹，不要一开始就大范围随机化。相机位置、曝光、白平衡、桌面背景尽量固定。

## 常见问题

如果相机报错，提示打不开 `/dev/video4`，通常是旧进程占用了相机：

```bash
fuser -v /dev/video4
pkill -f "opencv_camera_publisher" || true
```

如果录制器提示非法 topic，例如 `/franka/`，说明命令换行时把 topic 断开了。正确 topic 必须完整写成：

```text
/franka/robot_state_json
```

不能写成：

```text
/franka/
robot_state_json
```

如果缺少 `/joint_states`，确认终端 4 的机械臂控制命令最后带了这个 JSONL 路径：

```text
datasets/live/franka_fci_state.jsonl
```

如果夹爪显示 `max_width: 0`，或者按 `g` 提示 `gripper max_width is invalid`，说明 Franka Hand 需要 homing。可以在控制程序里按 `h`，或者单独运行：

```bash
cd ~/Codes/Franka
safe_controls/build/gripper_homing 192.168.0.110
```
