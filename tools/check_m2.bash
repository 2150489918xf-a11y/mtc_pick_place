#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")/.."
exec unshare --user --map-root-user --net --ipc --mount --propagation private bash -e <<'ISOLATED'
E="$HOME/work/environments/mtc_humble"
mount -t overlay overlay -o "lowerdir=$E/ros/opt/ros/humble:/opt/ros/humble" /opt/ros/humble
mount -t tmpfs tmpfs /dev/shm
ip link set lo up
unset DISPLAY WAYLAND_DISPLAY ROS_DISCOVERY_SERVER CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/dev/shm/log PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
source "$E/model/install/local_setup.bash"
colcon build --base-paths src --packages-select mtc_pick_place --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
mkdir -p "$HOME/work/results/mtc_pick_place"
CASE=$(mktemp -d "$HOME/work/results/mtc_pick_place/m2_XXXXXX")
python3 -B tools/run_m2.py "$CASE"
python3 -B tools/check_m2_preview.py "$CASE"
echo "M2 RESULT DIR $CASE"
ISOLATED
