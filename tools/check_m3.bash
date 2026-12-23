#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")/.."
if [ ! -d "$HOME/work/environments/mtc_humble" ]; then
  echo "M3 检查需要在 Ubuntu 开发机运行（ssh Ubuntu；隔离环境 ~/work/environments/mtc_humble）。" >&2
  echo "机械臂工控机只同步源码，不加载 MTC 环境，也不生成 M3 结果。" >&2
  exit 1
fi
PLATFORM_SETUP="${COBOT_MAGIC_MTC_SETUP:-}"
if [ -z "$PLATFORM_SETUP" ] || [ ! -f "$PLATFORM_SETUP" ]; then
  echo "M3 现在通过平台可选包 cobot_magic_mtc 规划；请把 COBOT_MAGIC_MTC_SETUP 指向平台 install/local_setup.bash。" >&2
  exit 1
fi
export PLATFORM_SETUP
exec unshare --user --map-root-user --net --ipc --mount --propagation private bash -e <<'ISOLATED'
E="$HOME/work/environments/mtc_humble"
mount -t overlay overlay -o "lowerdir=$E/ros/opt/ros/humble:/opt/ros/humble" /opt/ros/humble
mount -t tmpfs tmpfs /dev/shm
ip link set lo up
unset DISPLAY WAYLAND_DISPLAY ROS_DISCOVERY_SERVER CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/dev/shm/log PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
source "$E/model/install/local_setup.bash"
source "$PLATFORM_SETUP"
colcon build --base-paths src --packages-select mtc_pick_place --cmake-args -DCMAKE_BUILD_TYPE=Release -DMTC_BUILD_CUSTOM_TASK=ON
source install/local_setup.bash
mkdir -p "$HOME/work/results/mtc_pick_place"
CASE=$(mktemp -d "$HOME/work/results/mtc_pick_place/m3_XXXXXX")
python3 -B tools/run_m1.py
python3 -B tools/run_m2.py "$CASE"
python3 -B tools/run_m3.py "$CASE"
python3 -B tools/check_m2_preview.py "$CASE"
echo "M3 RESULT DIR $CASE"
ISOLATED
