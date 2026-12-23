#!/usr/bin/env bash
# Private solver comparison and loopback only. No field controller mode.
set -eo pipefail
export MODE=check INPUT=''
if [[ "$1" == --industrial-pc ]]; then
  pc=yes
  shift
else
  pc=no
fi
if [[ $# == 2 && ( $1 == --snapshot || $1 == --preview ) && -f "$2" ]]; then
  MODE="$1"
  INPUT="$(realpath "$2")"
elif [[ $# == 1 && $1 == --locked-bottle ]]; then
  MODE="$1"
  exec 3<&0
elif [[ $# != 0 ]]; then
  echo "usage: bash tools/check_m5.bash [--industrial-pc] [--snapshot file | --preview file]" >&2
  exit 2
fi
cd -- "$(dirname -- "$0")/.."
export ROOT="$PWD"
if [[ $pc == no ]]; then
  unset FIELD_REV
  export E="$HOME/work/environments/mtc_humble"
  export PLATFORM="$HOME/work/worktrees/cobot-magic-mtc-m4"
  export MODEL="$E/model/install"
  export P532_REFERENCE="$HOME/work/reference/p532_f9617bee"
  export SOLVER="$HOME/work/reference/p532_solver_f9617bee/build/check_scene"
  export SOLVER_SOURCE="$HOME/work/reference/p532_solver_f9617bee/src/yolo_grasp_scene/src/check_scene.cpp"
else
  export E="$HOME/work/environments/mtc_m5"
  export PLATFORM="$HOME/work/worktrees/cobot-magic-mtc-m5"
  export MODEL="$HOME/work/cobot_magic_ws/install"
fi
if [[ $pc == yes && "$MODE" != --locked-bottle ]]; then
  field="$HOME/work/projects/yolo_arm_grasp_p51"
  "$field/tools/start_p51" --check
  export P532_REFERENCE="$field/src/yolo_arm_grasp"
  export SOLVER="$field/install/yolo_grasp_scene/lib/yolo_grasp_scene/check_scene"
  export SOLVER_SOURCE="$field/src/yolo_grasp_scene/src/check_scene.cpp"
  export FIELD_REV="$(git -C "$field" rev-parse HEAD)"
fi
if [[ "$MODE" != --locked-bottle ]]; then
  test -x "$SOLVER" && test -f "$SOLVER_SOURCE" || { echo "missing P5.3.2 comparison solver" >&2; exit 1; }
fi
export PROJECT_REV="$(git rev-parse HEAD)"
export PLATFORM_REV="$(git -C "$PLATFORM" rev-parse HEAD)"
export HOST_NET="$(readlink /proc/self/ns/net)"
export HOST_IPC="$(readlink /proc/self/ns/ipc)"
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
exec unshare --user --map-root-user --net --ipc --mount --propagation private bash -e <<'ISOLATED'
mount -t overlay overlay -o "lowerdir=$E/ros/opt/ros/humble:/opt/ros/humble" /opt/ros/humble
mount -t tmpfs tmpfs /dev/shm
ip link set lo up
if [[ "$MODE" != --preview ]]; then unset DISPLAY; fi
unset WAYLAND_DISPLAY ROS_DISCOVERY_SERVER CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
unset FASTDDS_DEFAULT_PROFILES_FILE ROS_NAMESPACE ROS_SECURITY_KEYSTORE RMW_IMPLEMENTATION
export ROS_LOG_DIR=/dev/shm/log
source /opt/ros/humble/setup.bash
source "$MODEL/local_setup.bash"
source "$PLATFORM/install/local_setup.bash"
cd "$ROOT"
if [[ -f build/m5_install/local_setup.bash ]]; then
  source build/m5_install/local_setup.bash
else
  source install/local_setup.bash
fi
if [[ "$MODE" == --locked-bottle ]]; then
  exec python3 -B tools/plan_bottle.py <&3
fi
if [[ "$MODE" == --preview ]]; then
  test -n "$DISPLAY" || { echo "RViz requires a local desktop session" >&2; exit 1; }
  exec ros2 launch mtc_pick_place m2_preview.launch.py plan_file:="$INPUT" gui:=true playback_speed:=10.0
fi
mkdir -p "$HOME/work/results/mtc_pick_place"
CASE=$(mktemp -d "$HOME/work/results/mtc_pick_place/m5_XXXXXX")
echo "M5 RESULT DIR $CASE"
timeout 210 python3 -Bu tools/run_m5.py "$CASE"
if [[ "$MODE" == --snapshot ]]; then
  echo "M5 SNAPSHOT REVIEW $CASE/snapshot.mtc.json"
  exit 0
fi
timeout 90 python3 -Bu tools/m5_loopback.py "$CASE"
echo "M5 OFFLINE PASS $CASE"
ISOLATED
