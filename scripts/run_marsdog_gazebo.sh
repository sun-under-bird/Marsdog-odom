#!/usr/bin/env bash
set -e
CAPO_REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CAPO_SIM_VENV="${CAPO_SIM_VENV:-$HOME/capo_sim_venv}"
CAPO_GAZEBO_BUILD="${CAPO_GAZEBO_BUILD:-${CAPO_MARSDOG_WS:-$HOME/capo_marsdog_ws}/gazebo}"

source /opt/ros/humble/setup.bash
cmake -S "$CAPO_REPO_DIR/gazebo" -B "$CAPO_GAZEBO_BUILD" -DCMAKE_BUILD_TYPE=Release
cmake --build "$CAPO_GAZEBO_BUILD" --parallel
exec "$CAPO_SIM_VENV/bin/python" -B "$CAPO_REPO_DIR/integration/run_marsdog_gazebo.py" \
  --plugin "$CAPO_GAZEBO_BUILD/libmarsdog_gazebo.so" "$@"
