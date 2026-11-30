#!/usr/bin/env bash
set -e
CAPO_REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CAPO_SIM_VENV="${CAPO_SIM_VENV:-$HOME/capo_sim_venv}"
CAPO_MARSDOG_WS="${CAPO_MARSDOG_WS:-$HOME/capo_marsdog_ws}"
CAPO_GAZEBO_BUILD="${CAPO_GAZEBO_BUILD:-$CAPO_MARSDOG_WS/gazebo}"

source /opt/ros/humble/setup.bash
if [[ -r "$CAPO_MARSDOG_WS/install/setup.bash" ]]; then
  source "$CAPO_MARSDOG_WS/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-74}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
cmake -S "$CAPO_REPO_DIR/gazebo" -B "$CAPO_GAZEBO_BUILD" -DCMAKE_BUILD_TYPE=Release
cmake --build "$CAPO_GAZEBO_BUILD" --parallel
exec "$CAPO_SIM_VENV/bin/python" -B "$CAPO_REPO_DIR/integration/run_marsdog_gazebo.py" \
  --plugin "$CAPO_GAZEBO_BUILD/libmarsdog_gazebo.so" "$@"
