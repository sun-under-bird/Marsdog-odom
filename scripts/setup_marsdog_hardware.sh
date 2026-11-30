#!/usr/bin/env bash
set -e
CAPO_REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CAPO_BUILD_JOBS="${CAPO_BUILD_JOBS:-2}"
if ! [[ "$CAPO_BUILD_JOBS" =~ ^[1-9][0-9]*$ ]]; then
  echo "CAPO_BUILD_JOBS must be a positive integer" >&2
  exit 2
fi
# Limit both CMake and Make so native board builds do not use every CPU by default.
export CMAKE_BUILD_PARALLEL_LEVEL="$CAPO_BUILD_JOBS"
export MAKEFLAGS="${MAKEFLAGS:-} -j${CAPO_BUILD_JOBS} -l${CAPO_BUILD_JOBS}"
# The common build only compiles ROS nodes; it does not install/run a simulator.
exec bash "$CAPO_REPO_DIR/scripts/setup_marsdog_sim.sh" "$@"
