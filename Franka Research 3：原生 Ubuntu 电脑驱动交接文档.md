# Franka Research 3：原生 Ubuntu 电脑驱动交接文档

日期：2026-06-26  
目标：把之前在 WSL 中跑通的 Franka FCI / libfranka 流程，迁移到另一台原生 Ubuntu Linux 电脑上，用这台 Ubuntu 电脑直接驱动 Franka Research 3。

---

## 1. 当前结论

- 之前在 WSL 中已经验证过：`libfranka` 可以通过 FCI 读取 Franka 状态，`echo_robot_state 192.168.0.110` 最终成功返回机器人状态。
- WSL 中曾经出现过 `libfranka: UDP receive: Timeout`，后来通过 WSL mirrored networking 解决。迁移到原生 Ubuntu 后，网络链路会更直接，通常比 WSL 更适合作为 Franka 控制电脑。
- 原生 Ubuntu 电脑推荐用于后续真实 FCI 控制；WSL 保留用于学习、编译参考和文档备份即可。
- 不建议直接运行 `libfranka` 官方运动示例，尤其是 `generate_joint_position_motion`、`generate_cartesian_pose_motion`、`communication_test` 等，因为它们可能包含固定目标位姿，未确认路径前有碰撞风险。

---

## 2. 设备信息

| 项目 | 信息 |
|---|---|
| 机械臂型号 | Franka Research 3 / Arm3R |
| Arm 序列号 | `290102-2320348` |
| Control 序列号 | `295341-2320236` |
| Robot System | `5.7.1` |
| 已安装功能 | Franka Control Interface，OPC/UA |
| FCI 目标 IP | `192.168.0.110` |

说明：`Robot System 5.7.1` 对应建议使用 `libfranka 0.14.1`。不要直接升级到更高版本的 `libfranka`，除非确认 Franka 系统版本兼容。

---

## 3. 网络连接方式

Franka Control 有两个常见网络口：

| 接口 | 地址 | 用途 |
|---|---:|---|
| C2 / Shop Floor network | `192.168.0.110/24` | FCI 控制、Desk 访问 |
| X5 / Robot network | `192.168.3.1/24` | Robot network / 维护网络 |

驱动 Franka 时，Ubuntu 电脑网线应接到 Control 的 **C2 / Shop Floor** 网口。

Ubuntu 电脑建议配置为：

```text
IP address: 192.168.0.111
Netmask:    255.255.255.0
Gateway:    留空
DNS:        可留空
```

注意：

- 接 C2 口时，访问 `192.168.0.110` 是正常的。
- 接 C2 口时，`192.168.3.1` 不响应通常是正常现象，不代表机器人坏了。
- 如果需要访问 `192.168.3.1`，通常要切换到对应的 Robot network / X5 网络口或对应网络配置。

---

## 4. Ubuntu 网卡配置

先查看网卡名：

```bash
ip link
```

假设有线网卡叫 `enp3s0`，可以临时配置：

```bash
sudo ip addr flush dev enp3s0
sudo ip addr add 192.168.0.111/24 dev enp3s0
sudo ip link set enp3s0 up
```

验证连通性：

```bash
ping -c 3 192.168.0.110
```

如果能收到回复，说明 Ubuntu 到 Franka Control 的基础网络连通。

如果希望永久配置，可以用 NetworkManager：

```bash
nmcli device status
nmcli connection show
```

然后找到有线连接名，例如 `Wired connection 1`，执行：

```bash
sudo nmcli connection modify "Wired connection 1" \
  ipv4.method manual \
  ipv4.addresses 192.168.0.111/24 \
  ipv4.gateway "" \
  ipv4.dns ""

sudo nmcli connection down "Wired connection 1"
sudo nmcli connection up "Wired connection 1"
```

再次验证：

```bash
ip -4 addr
ping -c 3 192.168.0.110
```

---

## 5. 推荐 Ubuntu 环境

建议使用：

```text
Ubuntu 22.04 LTS 或 Ubuntu 24.04 LTS
有线网口直连 Franka Control C2
普通开发验证可先用标准内核
长期真实控制建议使用 PREEMPT_RT 实时内核
```

说明：

- 标准 Ubuntu 内核可以先用于 `echo_robot_state`、编译、低风险通信验证。
- 如果后续要长期稳定执行 FCI 实时控制，建议部署 PREEMPT_RT，并按 Franka 官方要求做实时权限、CPU 调度和网络优化。

---

## 6. 安装依赖

在 Ubuntu 上执行：

```bash
sudo apt update
sudo apt install -y \
  git build-essential cmake \
  libeigen3-dev libpoco-dev \
  liburdfdom-headers-dev libconsole-bridge-dev \
  libtinyxml2-dev \
  python3-pip
```

如果编译时找不到 Pinocchio / CMake 依赖，可以沿用之前 WSL 里成功过的方式安装 `pin`：

```bash
python3 -m pip install --user pin
```

然后构建时把 cmeel prefix 加入 `CMAKE_PREFIX_PATH`。

---

## 7. 获取和编译 libfranka

建议路径：

```bash
mkdir -p ~/franka
cd ~/franka
git clone --recursive https://github.com/frankaemika/libfranka.git
cd libfranka
git checkout 0.14.1
git submodule update --init --recursive
```

构建：

```bash
cmake -S ~/franka/libfranka -B ~/franka/libfranka/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTS=OFF \
  -DBUILD_EXAMPLES=ON \
  -DCMAKE_PREFIX_PATH=$HOME/.local/lib/python3.10/site-packages/cmeel.prefix

cmake --build ~/franka/libfranka/build --parallel 4
```

如果 Ubuntu / Python 版本不同，`cmeel.prefix` 路径可能不是上面这个。可以查找：

```bash
python3 - <<'PY'
import site
for p in site.getsitepackages() + [site.getusersitepackages()]:
    print(p)
PY

find ~/.local /usr/local -path '*cmeel.prefix' -type d 2>/dev/null
```

如果系统包依赖已经足够，也可以不传 `CMAKE_PREFIX_PATH`。

编译完成后，关键路径应为：

```text
~/franka/libfranka/build/libfranka.so
~/franka/libfranka/build/examples/echo_robot_state
```

---

## 8. Desk / FCI 启动条件

每次通过 Ubuntu 控制 Franka 前，需要现场确认：

1. 机械臂工作区清空，无人靠近运动范围。
2. 急停没有被按下，必要时可立即触达。
3. Franka Control 正常启动，不在 Rescue System。
4. Desk 可访问：`https://192.168.0.110`
5. Desk 中系统状态正常，例如 `System: Ready`。
6. 安全场景允许当前操作；不要在 `Idle` 场景下尝试录制或引导运动。
7. 在 Desk 中激活 FCI。

FCI 激活后，Ubuntu 才能用 `libfranka` 建立控制连接。

---

## 9. 通信验证

在 Ubuntu 上执行：

```bash
cd ~/franka/libfranka/build/examples
./echo_robot_state 192.168.0.110
```

成功现象：

- 能持续输出机器人状态 JSON。
- 没有 `UDP receive: Timeout`。
- `current_errors` 为空或没有阻塞性错误。
- `last_motion_errors` 为空或没有需要处理的运动错误。

之前 WSL 中最后一次成功读到的关节角大致为：

```text
[1.58336, -0.410819, 0.0116071, -2.58895,
 -0.0233884, 2.16308, 2.34944]
```

这只是历史状态记录，不要把它当成固定目标姿态直接执行。

---

## 10. 常见问题排查

### 10.1 ping 不通 `192.168.0.110`

检查：

```bash
ip -4 addr
ip route
nmcli device status
```

确认：

- 网线接在 Franka Control 的 C2 / Shop Floor。
- Ubuntu 网卡地址是 `192.168.0.111/24`。
- 没有配置错误网关。
- 没有连错到 `192.168.3.x` 网络。

### 10.2 `echo_robot_state` 报 `UDP receive: Timeout`

常见原因：

- Desk 中没有激活 FCI。
- FCI 被另一个客户端占用。
- Ubuntu 防火墙或网络策略阻挡 UDP。
- 网卡不在 `192.168.0.0/24`。
- Control 状态不是正常运行状态。

可以检查：

```bash
sudo ufw status
ping -c 3 192.168.0.110
```

如果只是通信验证，建议先关闭 Ubuntu 防火墙再测：

```bash
sudo ufw disable
```

### 10.3 Desk 显示 Rescue System

Rescue System 下机器人不可正常操作，也不要跑 FCI 或 Desk 任务。

处理建议：

1. 先尝试正常 Reboot。
2. 如果重启后仍进入 Rescue，下载系统日志。
3. 联系 Franka 支持或集成商。
4. 不要随意 Factory Reset，不要随意刷系统镜像。

### 10.4 Safety Rules / SMSS 报错

之前遇到过：

```text
Safety Rules have been violated
Type: SMSS
Safe Monitored Standstill
```

原因是当时处在 `Safety Scenario: Idle`，Idle 场景下安全规则会阻止手动引导、录制姿态或某些运动。

处理原则：

- 不要绕过 Watchman / Desk / 急停 / 安全输入。
- 需要 Safety Operator 按现场风险评估切换或配置合适的安全场景。
- 满足 `System: Ready` 和合适安全场景后，再录制姿态或运行任务。

---

## 11. 第一个安全动作建议

迁移到 Ubuntu 后，建议动作顺序：

1. 只做网络验证：`ping 192.168.0.110`
2. 只读状态：`echo_robot_state 192.168.0.110`
3. 确认 Desk、FCI、安全场景都正常。
4. 优先在 Desk 里用低速任务验证运动。
5. 如果一定要用 `libfranka` 做第一个真实运动，只做极小幅度、低速度、可预测的单关节测试。

推荐第一个真实 FCI 动作为：

```text
J7 正方向小幅转动 1°
速度 1%
现场有人看护
急停可立即触达
工作区完全清空
```

J7 是第 7 个关节，也就是末端法兰前最后一个腕部关节。在 `libfranka` 代码中对应数组下标 `6`。

---

## 12. 可选：编译本地安全 J7 小幅测试程序

Windows 工作区中已有一个示例源码：

```text
D:\Documents\机械臂\safe_j7_nudge.cpp
```

如果要在 Ubuntu 上使用，可以先复制到 Ubuntu：

```bash
mkdir -p ~/franka/tests
cp /mnt/d/Documents/机械臂/safe_j7_nudge.cpp ~/franka/tests/
```

如果是另一台独立 Ubuntu 电脑，则用 U 盘、scp 或 Git 手动复制该文件。

编译示例：

```bash
g++ -std=c++17 -O2 \
  -I$HOME/franka/libfranka/include \
  -I$HOME/franka/libfranka/examples \
  -I/usr/include/eigen3 \
  $HOME/franka/tests/safe_j7_nudge.cpp \
  -L$HOME/franka/libfranka/build \
  -lfranka \
  -Wl,-rpath,$HOME/franka/libfranka/build \
  -lpthread \
  -o $HOME/franka/tests/safe_j7_nudge
```

运行前必须确认 Desk 中 FCI 已激活、安全场景允许运动、工作区清空：

```bash
$HOME/franka/tests/safe_j7_nudge 192.168.0.110
```

如有任何异常、报警、路径不确定或现场不安全，不要运行。

---

## 13. 不要做的事情

- 不要在未确认目标姿态和路径的情况下运行官方运动示例。
- 不要在 `Idle` / `Recovery` / `Rescue System` 状态下尝试驱动机械臂。
- 不要为了方便而绕过 Watchman、Desk、急停、安全输入或 Safety Operator 流程。
- 不要把历史读到的关节角直接当成目标点执行。
- 不要把急停当作普通停止按钮使用；急停只用于紧急情况。
- 不要随意 Factory Reset 或刷系统镜像。

---

## 14. 交接清单

Ubuntu 电脑接手机械臂前，逐项确认：

- [ ] Ubuntu 有线网卡已设为 `192.168.0.111/24`
- [ ] 网线连接 Control C2 / Shop Floor
- [ ] `ping 192.168.0.110` 成功
- [ ] Desk 可访问 `https://192.168.0.110`
- [ ] Control 正常启动，不在 Rescue System
- [ ] Robot System 为 `5.7.1`
- [ ] `libfranka 0.14.1` 已编译成功
- [ ] Desk 中 FCI 已激活
- [ ] `echo_robot_state 192.168.0.110` 成功
- [ ] 安全场景允许当前操作
- [ ] 工作区清空，急停可立即触达
- [ ] 第一个真实运动使用低速、小幅、可预测动作

---

## 15. 推荐目录结构

```text
~/franka/
  libfranka/
    build/
      examples/
        echo_robot_state
  tests/
    safe_j7_nudge.cpp
    safe_j7_nudge
  notes/
```

---

## 16. 最短跑通流程

如果只想快速确认 Ubuntu 电脑已经能接管之前 WSL 的能力，按下面顺序：

```bash
# 1. 设置 Ubuntu 有线网卡
sudo ip addr flush dev enp3s0
sudo ip addr add 192.168.0.111/24 dev enp3s0
sudo ip link set enp3s0 up

# 2. 验证网络
ping -c 3 192.168.0.110

# 3. 编译 libfranka 0.14.1
mkdir -p ~/franka
cd ~/franka
git clone --recursive https://github.com/frankaemika/libfranka.git
cd libfranka
git checkout 0.14.1
git submodule update --init --recursive

cmake -S ~/franka/libfranka -B ~/franka/libfranka/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTS=OFF \
  -DBUILD_EXAMPLES=ON

cmake --build ~/franka/libfranka/build --parallel 4

# 4. 在 Desk 中手动 Activate FCI 后，只读验证
cd ~/franka/libfranka/build/examples
./echo_robot_state 192.168.0.110
```

到这里成功后，说明这台原生 Ubuntu 电脑已经具备通过 FCI 驱动 Franka 的基础条件。

