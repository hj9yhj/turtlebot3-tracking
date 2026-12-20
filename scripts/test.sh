#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
cmake -S src/course_tracking -B build/offline -DOFFLINE=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/offline -j4
ctest --test-dir build/offline --output-on-failure
OPENBLAS_NUM_THREADS=1 python3 scripts/verify.py
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select course_tracking --return-code-on-test-failure
colcon test-result --test-result-base build/course_tracking/test_results --verbose
python3 scripts/analyze.py results/offline
python3 scripts/analyze.py results/gazebo
