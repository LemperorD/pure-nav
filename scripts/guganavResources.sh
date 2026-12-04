#!/usr/bin/env bash
# Source this file to resolve the migrated model:// resources from any directory.
GUGANAV_ASSET_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../assets/simulation/guganav" && pwd)"
export GUGANAV_ASSET_ROOT
export GZ_SIM_RESOURCE_PATH="$GUGANAV_ASSET_ROOT/../cache:$GUGANAV_ASSET_ROOT/models:$GUGANAV_ASSET_ROOT/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export IGN_GAZEBO_RESOURCE_PATH="$GUGANAV_ASSET_ROOT/../cache:$GUGANAV_ASSET_ROOT/models:$GUGANAV_ASSET_ROOT/worlds${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}"
export GAZEBO_MODEL_PATH="$GUGANAV_ASSET_ROOT/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
