#!/usr/bin/env bash
# Run in a working copy. This replaces the training logs and the active model.
set -eo pipefail
cd "$(dirname "$0")/.."
export OPENBLAS_NUM_THREADS=1
cmake -S src/course_tracking -B build/offline -DOFFLINE=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/offline -j4
python3 scripts/train.py
python3 scripts/calibrate_bc.py
for idx in 0 124 154 259; do
    python3 scripts/refine_bc.py "$idx"
done
for idx in 124 154 259; do
    for penalty in 1.5 2.5; do python3 scripts/refine_bc.py "$idx" "$penalty"; done
done
for idx in 124 259; do
    for penalty in 1.7 1.9; do python3 scripts/refine_bc.py "$idx" "$penalty"; done
done
python3 scripts/select_bc.py
python3 scripts/verify.py
