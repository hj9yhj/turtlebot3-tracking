#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"
source /opt/ros/humble/setup.bash
bin=install/course_tracking/lib/course_tracking
overlay=install/course_tracking/lib/libpath_overlay.so
if [[ ! -x "$bin/tracker" || ! -x "$bin/sim" || ! -f "$overlay" ||
      src/course_tracking/src/overlay.cpp -nt "$overlay" ]] ||
   [[ -n "$(find src/course_tracking/src src/course_tracking/solver src/course_tracking/CMakeLists.txt -type f ! -name overlay.cpp -newer "$(readlink -f "$bin/tracker")" -print -quit)" ]]; then
  echo "正在构建轨迹跟踪演示…"
  colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
fi
source scripts/env.sh
exec /usr/bin/python3 scripts/demo.py "$@"
