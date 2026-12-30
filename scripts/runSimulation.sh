#!/usr/bin/env bash
# Gazebo Sim + native navigation + Web, with unified child cleanup.
# 场景参数：config/simulation.yaml；自瞄场景：config/simulation/autoaim.yaml；
# 完整参数索引：config/README.md。
if [[ -n "${DISPLAY:-}" ]]; then export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"; fi
set -Eeuo pipefail
SIM_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SIM_GUI=1
SIM_RVIZ=0
SIM_ROS2_BRIDGE=0
SIM_AUTOAIM=1
SIM_VIRTUAL_CAMERA=0
SIM_SELECTION=()
SIM_NAV_ARGS=()
SIM_CONFIG="$SIM_ROOT/config/simulation.yaml"
SIM_CUSTOM_CONFIG=0
SIM_WORLD=rmul_2026
SIM_RUN_DIR="${PURE_NAV_SIM_RUN_DIR:-$SIM_ROOT/run}"
# 默认入口为双车型赛场。旧场景参数继续走单车生成器。
if [[ "${1:-}" == "--single" ]]; then
  shift
elif [[ " $* " != *" --config "* && " $* " != *" --team "* && " $* " != *" --target-distance "* && " $* " != *" --virtual-camera "* ]]; then
  source "$SIM_ROOT/scripts/simulation/guganavResources.sh"
  python3 -B "$SIM_ROOT/scripts/simulation/prepareGuganavVisuals.py"
  exec python3 -Bs "$SIM_ROOT/scripts/simulation/arena.py" "$@"
fi
while (( $# )); do
  case "$1" in
    -h|--help)
      cat <<'EOF'
用法：bash scripts/runSimulation.sh [选项] [导航参数]
  --world NAME         场地（rmul_2026 / rmuc_2026 / rmuc2027_mjarena / rmuc2027_official，默认 rmul_2026）
  --rune-mode MODE     能量机关模式 small（匀速）或 large（变速）
  --robot NAME         整车模型（默认 lidar_chassis_robot）
  --team red|blue      出生方（默认 red）
  --target-distance M 自瞄目标车距离（默认 1.2 m）
  --config FILE       改用已有仿真配置，与以上资源选项互斥
  --no-autoaim        只运行导航工作台
  --gui               打开 Gazebo GUI 和渲染传感器
  --rviz              同时启动本地 Qt5/OpenGL RViz 风格 3D 调试窗口 (bin/pure_nav_rviz)
  --ros2-bridge       同时启动 ROS 2 RViz2 显示转发桥 (bin/pure_nav_ros2_bridge)
  --virtual-camera    自瞄退回理想虚拟相机，不启用 Gazebo 渲染相机
  --spin-rate RAD_S   移动任务中持续自转，非零 rad/s，正值逆时针，默认普通模式
导航参数如 --goal X Y、--duration SECONDS、--planner 和 --controller。
导航 Web 默认 127.0.0.1:8080，自瞄 Web 默认 127.0.0.1:8081。
EOF
      exit 0 ;;
    --no-autoaim) SIM_AUTOAIM=0; shift ;;
    --no-gui) SIM_GUI=0; shift ;;
    --gui) SIM_GUI=1; shift ;;
    --rviz) SIM_RVIZ=1; shift ;;
    --no-rviz) SIM_RVIZ=0; shift ;;
    --ros2-bridge) SIM_ROS2_BRIDGE=1; shift ;;
    --no-ros2-bridge) SIM_ROS2_BRIDGE=0; shift ;;
    --virtual-camera) SIM_VIRTUAL_CAMERA=1; shift ;;
    --world|--robot|--team|--target-distance|--rune-mode|--rune-direction|--outpost-direction)
      [[ $# -ge 2 ]] || { echo "$1 缺少参数" >&2; exit 1; }
      if [[ "$1" == "--world" ]]; then SIM_WORLD="$2"; fi
      SIM_SELECTION+=("$1" "$2"); shift 2 ;;
    --config)
      [[ $# -ge 2 ]] || { echo '--config 缺少参数' >&2; exit 1; }
      SIM_CONFIG="$2"; SIM_CUSTOM_CONFIG=1; shift 2 ;;
    *) SIM_NAV_ARGS+=("$1"); shift ;;
  esac
done
if (( SIM_GUI )) && [[ -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
  echo '无桌面显示，跳过 Gazebo GUI。' >&2
  SIM_GUI=0
fi
if (( SIM_CUSTOM_CONFIG && ${#SIM_SELECTION[@]} )); then
  echo '--config 不能与 --world/--robot/--team/--target-distance 同时使用' >&2
  exit 1
fi
if (( SIM_GUI || (SIM_AUTOAIM && ! SIM_VIRTUAL_CAMERA) )); then
  SIM_NAV_ARGS+=("--render-sensors")
fi
set -- "${SIM_NAV_ARGS[@]}"
if [[ ! -x "$SIM_ROOT/bin/pure_nav_sim_navigation" ]]; then
  echo '先运行: bash scripts/autoBuild.sh project -D PURE_NAV_WITH_GAZEBO_SIM=ON' >&2
  exit 1
fi
if (( SIM_GUI )) && ! command -v gz >/dev/null; then
  echo '未找到 Gazebo Sim gz sim -g' >&2
  exit 1
fi
export GZ_PARTITION="${GZ_PARTITION:-pure_nav_sim}"

# Keep this script's snapshot fixed so the Web command mailbox always matches.
for arg in "$@"; do
  if [[ "$arg" == "--autoaim-snapshot" || "$arg" == "--snapshot" || "$arg" == "--fast" || "$arg" == "--check-config" ]]; then
    echo '本脚本用于实时 Web 仿真；--snapshot/--autoaim-snapshot/--fast/--check-config 请直接调用二进制。' >&2
    exit 1
  fi
done
# Make the migrated model and mesh resources available to the server and GUI.
source "$SIM_ROOT/scripts/simulation/guganavResources.sh"
python3 "$SIM_ROOT/scripts/simulation/prepareGuganavVisuals.py"
if (( ! SIM_CUSTOM_CONFIG )); then
  if [[ "$SIM_WORLD" == "rmuc_2026" || "$SIM_WORLD" == "rmuc2027_official" || "$SIM_WORLD" == "rmuc2027_mjarena" ]]; then
    SIM_SELECTION+=(--outpost --rune)
  fi
  if (( SIM_AUTOAIM )); then SIM_SELECTION+=(--target-robot); fi
  if (( SIM_GUI || (SIM_AUTOAIM && ! SIM_VIRTUAL_CAMERA) )); then
    SIM_SELECTION+=(--render-sensors)
  fi
  SIM_SELECTION+=(--output "$SIM_RUN_DIR/guganav/simulation.yaml")
  SIM_CONFIG="$(python3 "$SIM_ROOT/scripts/simulation/prepareGuganavSimulation.py" "${SIM_SELECTION[@]}")"
fi
mkdir -p "$SIM_RUN_DIR"
SIM_CHILDREN=()
cleanup() {
  trap - EXIT INT TERM
  for pid in "${SIM_CHILDREN[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  for pid in "${SIM_CHILDREN[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
SIM_AIM_ARGS=()
SIM_WEB_ARGS=()
if (( SIM_AUTOAIM )); then
  SIM_AIM_ARGS+=(--autoaim-config "$SIM_ROOT/config/simulation/autoaim.yaml"
                --autoaim-snapshot "$SIM_RUN_DIR/autoaim.json")
  SIM_WEB_ARGS+=(--autoaim-snapshot "$SIM_RUN_DIR/autoaim.json"
                 --autoaim-port "${PURE_NAV_SIM_AUTOAIM_PORT:-8081}")
fi
"$SIM_ROOT/bin/pure_nav_sim_navigation" "${SIM_AIM_ARGS[@]}" --config "$SIM_CONFIG" --snapshot "$SIM_RUN_DIR/navigation.json" "$@" &
SIM_CHILDREN+=("$!")
SIM_PRIOR_ARGS=()
if (( ! SIM_CUSTOM_CONFIG )) && [[ -f "$SIM_ROOT/assets/simulation/maps/$SIM_WORLD.yaml" ]]; then
  SIM_PRIOR_ARGS+=(--prior-map "$SIM_ROOT/assets/simulation/maps/$SIM_WORLD.yaml")
fi
python3 "$SIM_ROOT/src/ui/web/server.py" "${SIM_PRIOR_ARGS[@]}" "${SIM_WEB_ARGS[@]}" --snapshot "$SIM_RUN_DIR/navigation.json" \
  --host "${PURE_NAV_SIM_HOST:-127.0.0.1}" --port "${PURE_NAV_SIM_PORT:-8080}" &
SIM_CHILDREN+=("$!")
if (( SIM_GUI )); then
  gz sim -g --gui-config "$SIM_ROOT/assets/simulation/gui/gui.config" &
  SIM_CHILDREN+=("$!")
fi
if (( SIM_RVIZ )) && [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]] && [[ -x "$SIM_ROOT/bin/pure_nav_rviz" ]]; then
  "$SIM_ROOT/bin/pure_nav_rviz" --snapshot "$SIM_RUN_DIR/navigation.json" &
  SIM_CHILDREN+=("$!")
fi
if (( SIM_ROS2_BRIDGE )) && [[ -x "$SIM_ROOT/bin/pure_nav_ros2_bridge" ]]; then
  "$SIM_ROOT/bin/pure_nav_ros2_bridge" --snapshot "$SIM_RUN_DIR/navigation.json" &
  SIM_CHILDREN+=("$!")
fi
# 自瞄默认走 Gazebo 渲染相机；启动后若数秒内仍无相机帧，提示回退虚拟相机。
if (( SIM_AUTOAIM )) && (( ! SIM_VIRTUAL_CAMERA )); then
  (
    for _ in {1..10}; do
      sleep 1
      if grep -q '"data_url":"data:image/jpeg;base64,' \
          "$SIM_RUN_DIR/autoaim.json" 2>/dev/null; then
        exit 0
      fi
    done
    echo '警告：启动 10 秒内未收到 Gazebo 渲染相机帧，可能是 EGL / 无头渲染环境不可用。' >&2
    echo '      可改用 bash scripts/runSimulation.sh --virtual-camera 退回理想虚拟相机。' >&2
  ) &
fi
wait -n "${SIM_CHILDREN[@]}"
