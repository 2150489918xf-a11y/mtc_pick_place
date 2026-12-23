#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")/.."
if [ ! -d "$HOME/work/environments/mtc_humble" ]; then
  echo "M4 检查需要在 Ubuntu 开发机运行（ssh Ubuntu；隔离环境 ~/work/environments/mtc_humble）。" >&2
  echo "机械臂工控机只同步源码，不加载 MTC 环境，也不生成 M4 结果。" >&2
  exit 1
fi
PLATFORM_SETUP="${COBOT_MAGIC_MTC_SETUP:-}"
if [ -z "$PLATFORM_SETUP" ] || [ ! -f "$PLATFORM_SETUP" ]; then
  echo "M4 通过平台可选包 cobot_magic_mtc 规划；请把 COBOT_MAGIC_MTC_SETUP 指向平台 install/local_setup.bash。" >&2
  exit 1
fi
PLATFORM_INSTALL="$(cd "$(dirname "$PLATFORM_SETUP")" && pwd)"
PLATFORM_ROOT="${COBOT_MAGIC_MTC_SOURCE:-$(cd "$PLATFORM_INSTALL/.." && pwd)}"
P532_REFERENCE="${P532_REFERENCE:-$HOME/work/reference/p532_f9617bee}"
if [ ! -d "$P532_REFERENCE/yolo_arm_grasp" ]; then
  echo "缺少只读 P5.3.2 模拟参考快照：$P532_REFERENCE/yolo_arm_grasp" >&2
  echo "M4.4 只加载原 P5.3.2 f9617bee 的纯逻辑，不修改旧项目；请按 M4 文档准备只读快照。" >&2
  exit 1
fi
export PLATFORM_SETUP P532_REFERENCE
export PROJECT_REV="$(git rev-parse HEAD)"
export PLATFORM_REV="$(git -C "$PLATFORM_ROOT" rev-parse HEAD)"
export PLATFORM_ROOT
echo "project_commit=$PROJECT_REV"
echo "platform_commit=$PLATFORM_REV"
echo "platform_root=$PLATFORM_ROOT"
echo "platform_setup=$PLATFORM_SETUP"
echo "p532_reference=$P532_REFERENCE"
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
cd ~/work/projects/mtc_pick_place
echo "platform_prefix=$(ros2 pkg prefix cobot_magic_mtc)"
colcon build --base-paths src --packages-select mtc_pick_place \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DMTC_BUILD_CUSTOM_TASK=ON
source install/local_setup.bash
echo "project_prefix=$(ros2 pkg prefix mtc_pick_place)"
mkdir -p "$HOME/work/results/mtc_pick_place"
CASE=$(mktemp -d "$HOME/work/results/mtc_pick_place/m4_XXXXXX")
{
  echo "project_commit=${PROJECT_REV:-unknown}"
  echo "platform_commit=${PLATFORM_REV:-unknown}"
  echo "platform_root=${PLATFORM_ROOT:-unknown}"
  echo "platform_setup=$PLATFORM_SETUP"
  echo "p532_reference=$P532_REFERENCE"
  echo "model_prefix=$(ros2 pkg prefix agx_arm_moveit)"
  echo "platform_prefix=$(ros2 pkg prefix cobot_magic_mtc)"
  echo "project_prefix=$(ros2 pkg prefix mtc_pick_place)"
} > "$CASE/versions.txt"
echo "M4 RESULT DIR $CASE"
python3 -B tools/run_m4.py "$CASE"
python3 -B tools/check_m4_preview.py "$CASE"
python3 -B tools/run_m4_sim.py "$CASE"
echo "--- M1/M2/M3 untimed compatibility regression ---"
python3 -B tools/run_m1.py
COMPAT=$(mktemp -d "$HOME/work/results/mtc_pick_place/m3_compat_XXXXXX")
python3 -B tools/run_m2.py "$COMPAT"
python3 -B tools/run_m3.py "$COMPAT"
python3 -B tools/check_m2_preview.py "$COMPAT"
echo "M4 RESULT DIR $CASE"
echo "M3 COMPAT RESULT DIR $COMPAT"
ISOLATED
