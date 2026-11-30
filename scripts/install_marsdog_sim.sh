#!/usr/bin/env bash
set -e
CAPO_REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CAPO_SIM_VENV="${CAPO_SIM_VENV:-$HOME/capo_sim_venv}"

source /opt/ros/humble/setup.bash
if [[ ! -x "$CAPO_SIM_VENV/bin/python" ]]; then
  python3 -m venv --system-site-packages "$CAPO_SIM_VENV"
fi
"$CAPO_SIM_VENV/bin/python" -m pip install -r "$CAPO_REPO_DIR/integration/requirements-marsdog-sim.txt"
exec bash "$CAPO_REPO_DIR/scripts/setup_marsdog_sim.sh"
