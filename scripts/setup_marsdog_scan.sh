#!/usr/bin/env bash
set -eo pipefail

if [[ $# -ne 1 ]]; then
  echo "Usage: bash scripts/setup_marsdog_scan.sh /path/to/lingmao-source" >&2
  exit 2
fi

source /opt/ros/humble/setup.bash
scripts_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
scan_revision="$(git -C "$1" rev-parse HEAD)"
scan_ws="${CAPO_SCAN_WS:-$HOME/capo_scan_ws}/$scan_revision"
mkdir -p "$scan_ws/src"

# Stage only the CPU planner, motion server, and their ROS interfaces.
git -C "$1" archive "$scan_revision" \
  interfaces/ros2/marsdog_interfaces \
  robotics/ros2/src/robot_local_motion \
  robotics/ros2/src/robot_scan_motion \
  third_party/scan_planner/src/{bspline_opt,path_searching,plan_env,plan_manage,scan_planner_msgs,traj_utils} \
  | tar -xf - -C "$scan_ws/src"

# Apply the Gazebo turn controller to the staged copy.
patch --batch --forward --fuzz=0 -d "$scan_ws/src" -p1 < "$scripts_dir/patches/scan_gazebo_turns.patch"

# Normalize the upstream visualization sources before applying the patches.
sed -i 's/\r$//' \
  "$scan_ws/src/third_party/scan_planner/src/traj_utils/src/planning_visualization.cpp" \
  "$scan_ws/src/third_party/scan_planner/src/plan_manage/include/plan_manage/scan_replan_fsm.h" \
  "$scan_ws/src/third_party/scan_planner/src/plan_manage/src/scan_replan_fsm.cpp"
patch --batch --forward --fuzz=0 -d "$scan_ws/src" -p1 < "$scripts_dir/patches/scan_rviz.patch"
patch --batch --forward --fuzz=0 -d "$scan_ws/src" -p1 < "$scripts_dir/patches/scan_collision_footprint.patch"
patch --batch --forward --fuzz=0 -d "$scan_ws/src" -p1 < "$scripts_dir/patches/scan_rviz_follow.patch"
patch --batch --forward --fuzz=0 -d "$scan_ws/src" -p1 < "$scripts_dir/patches/scan_spatial_progress.patch"
patch --batch --forward --fuzz=0 -d "$scan_ws/src" -p1 < "$scripts_dir/patches/scan_yaw_rate_feedback.patch"
patch --batch --forward --fuzz=0 -d "$scan_ws/src" -p1 < "$scripts_dir/patches/scan_follow_progress.patch"
patch --batch --forward --fuzz=0 -d "$scan_ws/src" -p1 < "$scripts_dir/patches/scan_follow_wait_route.patch"

python3 - "$scan_ws/src/robotics/ros2/src/robot_scan_motion/robot_scan_motion/native_controller.py" <<'PY'
from pathlib import Path
import sys

path = Path(sys.argv[1])
source = path.read_text()
# The hardware launcher forces wall time. Gazebo odometry and spline stamps use /clock.
wall_clock = "require_depth=True,use_sim_time=False)"
sim_clock = 'require_depth=True,use_sim_time=bool(node.get_parameter("use_sim_time").value))'
if source.count(wall_clock) == 1:
    path.write_text(source.replace(wall_clock, sim_clock))
elif 'use_sim_time=node.p.get("use_sim_time",False)' not in source:
    raise SystemExit("Check the native SCAN controller's use_sim_time parameter for this source version")
PY

colcon --log-base "$scan_ws/log" build --base-paths "$scan_ws/src" \
  --build-base "$scan_ws/build" --install-base "$scan_ws/install" \
  --merge-install --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DMARSDOG_INTERFACES_ONLY=ON -DBUILD_TESTING=OFF

printf 'SCAN source %s\nsource "%s/install/local_setup.bash"\n' "$scan_revision" "$scan_ws"
