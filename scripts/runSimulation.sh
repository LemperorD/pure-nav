#!/usr/bin/env bash
# Unified native simulation entry; uses the original guganav physics assets.
set -Eeuo pipefail
SIM_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec bash "$SIM_ROOT/scripts/runGazeboSim.sh" "$@"
