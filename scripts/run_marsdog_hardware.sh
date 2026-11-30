#!/usr/bin/env bash
set -e
CAPO_REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MARSDOG_SDK="${MARSDOG_SDK:-$CAPO_REPO_DIR/assets/marsdog_sdk}"
CAPO_MARSDOG_WS="${CAPO_MARSDOG_WS:-$HOME/capo_marsdog_ws}"
source /opt/ros/humble/setup.bash
source "$CAPO_MARSDOG_WS/install/setup.bash"
exec ros2 launch fusion_estimator marsdog_capo_hardware.launch.py sdk_path:="$MARSDOG_SDK" "$@"
