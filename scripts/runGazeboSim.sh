#!/usr/bin/env bash
# Gazebo Sim + native navigation + Web, with unified child cleanup.
export QT_QPA_PLATFORM=xcb
set -Eeuo pipefail
SIM_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Make the migrated model and mesh resources available to the server and GUI.
source "$SIM_ROOT/scripts/guganavResources.sh"
SIM_GUI=0
if [[ "${1:-}" == "--gui" ]]; then
  SIM_GUI=1
  shift
fi
if [[ ! -x "$SIM_ROOT/bin/pure_nav_sim_navigation" ]]; then
  echo '先运行: bash scripts/autoBuild.sh project -D PURE_NAV_WITH_GAZEBO_SIM=ON' >&2
  exit 1
fi
if (( SIM_GUI )) && ! command -v gz >/dev/null; then
  echo '未找到 Gazebo Sim gz sim -g' >&2
  exit 1
fi
export GZ_PARTITION="${GZ_PARTITION:-pure_nav_sim}"

SIM_CHILDREN=()
cleanup() {
  trap - EXIT INT TERM
  for pid in "${SIM_CHILDREN[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  for pid in "${SIM_CHILDREN[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
# Keep this script's snapshot fixed so the Web command mailbox always matches.
for arg in "$@"; do
  if [[ "$arg" == "--snapshot" || "$arg" == "--fast" || "$arg" == "--check-config" ]]; then
    echo '本脚本用于实时 Web 仿真；--snapshot/--fast/--check-config 请直接调用二进制。' >&2
    exit 1
  fi
done
"$SIM_ROOT/bin/pure_nav_sim_navigation" --config "$SIM_ROOT/config/simulation_gazebosim.yaml" --snapshot "$SIM_ROOT/run/navigation.json" "$@" &
SIM_CHILDREN+=("$!")
python3 "$SIM_ROOT/src/ui/web/server.py" --snapshot "$SIM_ROOT/run/navigation.json" \
  --host "${PURE_NAV_SIM_HOST:-127.0.0.1}" --port "${PURE_NAV_SIM_PORT:-8080}" &
SIM_CHILDREN+=("$!")
if (( SIM_GUI )); then
  gz sim -g &
  SIM_CHILDREN+=("$!")
fi
wait -n "${SIM_CHILDREN[@]}"
