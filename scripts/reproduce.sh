#!/usr/bin/env bash
# Complete rerun into a new directory, leaving the archived comparisons intact.
set -eo pipefail
cd "$(dirname "$0")/.."
base="${1:-results/repeat-$(date +%Y%m%d-%H%M%S)}"
bash scripts/test.sh
source scripts/env.sh
for backend in offline gazebo; do
  python3 scripts/batch.py "$backend" --jobs "${JOBS:-4}" --out "$base/$backend"
  python3 scripts/analyze.py "$base/$backend"
done
