# Franka 数据采集操作手册

这套流程使用 `safe_controls` 直接控制真实机械臂，ROS2 只负责发布相机、桥接状态/动作、录制 rosbag。


guvcview -d /dev/video4
事实查看相机画面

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
单第三视角 RGB 图像 + 语言指令 + proprio -> action chunk
```

第一版数据格式固定为：

```text
图像:      /camera/image_raw，1280x720，15 Hz，rgb8
proprio:   8 维 [ee_x, ee_y, ee_z, ee_qx, ee_qy, ee_qz, ee_qw, gripper_width]
action:    7 维 [dx, dy, dz, drx, dry, drz, gripper_action]
语言指令:  每条 episode 的 --task
```

采集时 rosbag 里记录的是控制程序真实发出的笛卡尔速度命令：

```text
/teleop/action_json: [vx, vy, vz, wx, wy, wz, gripper_action]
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

## 终端 1：启动相机

```bash
cd ~/Codes/Franka
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

ros2 run franka_data_collection opencv_camera_publisher \
  --camera 4 \
  --width 1280 \
  --height 720 \
  --fps 15 \
  --encoding rgb8
```

如果需要检查相机帧率，在另一个终端运行：

```bash
source /opt/ros/humble/setup.bash
ros2 topic hz /camera/image_raw
```

期望帧率约为 `15 Hz`。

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
/franka/proprio_json     8 维 proprio [ee_x, ee_y, ee_z, ee_qx, ee_qy, ee_qz, ee_qw, gripper_width]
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
  --task "pick up the block" \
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
/franka/proprio_json       OpenVLA 直接使用的 8 维 proprio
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
/franka/proprio_json   proprio 是否有 8 维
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
  --output-dir datasets/openvla_intermediate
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
image_t + proprio_t + instruction -> action_t
```

转换器会把控制程序记录的笛卡尔速度命令积分成每个图像 step 的 delta pose：

```text
action = [dx, dy, dz, drx, dry, drz, gripper_action]
```

同时保留调试字段：

```text
cartesian_velocity_command = [vx, vy, vz, wx, wy, wz]
```

字段包含：

```text
step_id
timestamp
image_path
instruction
proprio      8 维
action       7 维
done
success
q / dq / ee_pose / gripper_state  调试用附加字段
```

如果只想转换最新一条：

```bash
latest="$(ls -td datasets/rosbags/20* | head -1)"
ros2 run franka_data_collection convert_rosbag_to_openvla \
  --input "$latest" \
  --output-dir datasets/openvla_intermediate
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
proprio_len = 8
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

生成 15Hz 预览视频：

```bash
ffmpeg -y -framerate 15 \
  -i "$ep/images/%06d.jpg" \
  -c:v libx264 \
  -pix_fmt yuv420p \
  "$ep/replay.mp4"

xdg-open "$ep/replay.mp4"
```

如果要给最新转换的 episode 生成视频：

```bash
cd ~/Codes/Franka

ep="$(ls -td datasets/openvla_intermediate/20* | head -1)"
echo "$ep"

ffmpeg -y -framerate 15 \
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
查看每个 step 的 image / action / proprio / gripper_state
拖动滑条逐帧看图像
点击播放按 15Hz 浏览图像序列
一键生成 replay.mp4
在页面内播放 replay.mp4
```

注意：

```text
UI 只读取 datasets/rosbags 和 datasets/openvla_intermediate
点击“转换当前”会调用 convert_rosbag_to_openvla
点击“生成视频”会调用 ffmpeg
如果端口 7860 被占用，可以换端口：
```

```bash
python3 scripts/franka_data_browser.py --port 7861
```

## OpenVLA 数据质量检查

每采完一批数据，至少检查下面这些项：

```text
[ ] rosbag 每条 episode 都包含 8 个必录 topic
[ ] /camera/image_raw 平均帧率接近 15 Hz
[ ] 图像里夹爪、物体、目标区域全程不出画
[ ] metadata.json 的 success 标记正确
[ ] 转换后 data.jsonl 的 step 数大于 0
[ ] proprio 是 8 维
[ ] action 是 7 维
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
