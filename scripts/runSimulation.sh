#!/usr/bin/env bash
# Unified native simulation entry; uses the original guganav physics assets.
export QT_QPA_PLATFORM=xcb
set -Eeuo pipefail
SIM_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec bash "$SIM_ROOT/scripts/simulation/runGazeboSim.sh" "$@"
