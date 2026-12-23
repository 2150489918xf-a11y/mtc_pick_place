#!/usr/bin/env bash
# Open the isolated single-window RViz preview for one combined plan file.
set -e
if [ $# -ne 1 ]; then
  echo "usage: tools/preview_m2.bash <preview_direct.json or preview_legacy_*.json>" >&2
  exit 2
fi
if [ ! -d "$HOME/work/environments/mtc_humble" ]; then
  echo "M2 预览需要在 Ubuntu 开发机运行（ssh Ubuntu；隔离环境 ~/work/environments/mtc_humble）。" >&2
  echo "结果目录也在 Ubuntu 开发机的 ~/work/results/mtc_pick_place/ 下。" >&2
  exit 1
fi
PLAN="$1"
case "$PLAN" in
  /*) ;;
  *) PLAN="$(realpath "$PLAN")" ;;
esac
if [ ! -f "$PLAN" ]; then
  echo "missing plan file: $PLAN" >&2
  exit 1
fi
if [ -z "${DISPLAY:-}" ]; then
  echo "DISPLAY is not set; run this from the Ubuntu desktop session" >&2
  exit 1
fi
export PLAN
cd -- "$(dirname -- "$0")/.."
exec unshare --user --map-root-user --net --ipc --mount --propagation private bash -e <<'ISOLATED'
E="$HOME/work/environments/mtc_humble"
mount -t overlay overlay -o "lowerdir=$E/ros/opt/ros/humble:/opt/ros/humble" /opt/ros/humble
mount -t tmpfs tmpfs /dev/shm
ip link set lo up
unset WAYLAND_DISPLAY ROS_DISCOVERY_SERVER CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/dev/shm/log PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
source "$E/model/install/local_setup.bash"
platform_setup="${COBOT_MAGIC_MTC_SETUP:-$HOME/work/worktrees/cobot-magic-mtc-m4/install/local_setup.bash}"
if [ -f "$platform_setup" ]; then
  source "$platform_setup"
fi
cd "$HOME/work/projects/mtc_pick_place"
colcon build --base-paths src --packages-select mtc_pick_place --cmake-args -DCMAKE_BUILD_TYPE=Release -DMTC_BUILD_CUSTOM_TASK=OFF
source install/local_setup.bash
exec ros2 launch mtc_pick_place m2_preview.launch.py plan_file:="$PLAN" gui:=true
ISOLATED
