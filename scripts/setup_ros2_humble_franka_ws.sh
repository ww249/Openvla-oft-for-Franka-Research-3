#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="${ROOT_DIR}/ros2_ws"
FRANKA_ROS2_TAG="${FRANKA_ROS2_TAG:-v2.5.0}"

sudo apt update
sudo apt install -y ca-certificates curl dirmngr gnupg lsb-release software-properties-common
sudo add-apt-repository -y universe
sudo sh -c "printf '%s\n' \
  'deb http://cn.archive.ubuntu.com/ubuntu/ jammy-updates main restricted universe multiverse' \
  'deb http://cn.archive.ubuntu.com/ubuntu/ jammy-backports main restricted universe multiverse' \
  > /etc/apt/sources.list.d/ubuntu-jammy-updates.list"
if ! sudo curl --connect-timeout 5 --max-time 15 -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg; then
  sudo mkdir -p /root/.gnupg
  sudo chmod 700 /root/.gnupg
  sudo gpg --no-default-keyring \
    --keyring /usr/share/keyrings/ros-archive-keyring.gpg \
    --keyserver hkp://keyserver.ubuntu.com:80 \
    --recv-keys C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654
fi
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu/ $(. /etc/os-release && echo "${UBUNTU_CODENAME}") main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null

sudo apt update
sudo apt install -y \
  curl \
  git \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  ros-humble-desktop \
  ros-humble-moveit \
  ros-humble-moveit-servo \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-control-msgs \
  ros-humble-rosbag2-storage-mcap

sudo rosdep init 2>/dev/null || true
rosdep update --rosdistro humble

mkdir -p "${WS_DIR}/src"

if [[ ! -d "${WS_DIR}/src/franka_ros2/.git" ]]; then
  git clone --branch "${FRANKA_ROS2_TAG}" \
    https://github.com/frankarobotics/franka_ros2.git \
    "${WS_DIR}/src/franka_ros2"
fi

if [[ -f "${WS_DIR}/src/franka_ros2/franka.repos" ]]; then
  vcs import "${WS_DIR}/src" < "${WS_DIR}/src/franka_ros2/franka.repos"
fi

source /opt/ros/humble/setup.bash
rosdep install --from-paths "${WS_DIR}/src" --ignore-src -r -y

cd "${WS_DIR}"
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

echo "Done. Run:"
echo "  source /opt/ros/humble/setup.bash"
echo "  source ${WS_DIR}/install/setup.bash"
