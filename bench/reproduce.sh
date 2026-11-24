#!/usr/bin/env bash
# reproduce.sh [data_dir]: build, unit test, run on the 6 scans, compare counts with runs/kitti6_r1.json.
# Timings differ per machine and are not compared; point counts must match exactly.
set -euo pipefail
cd "$(dirname "$0")/.."
data=${1:-bench/data}
cmake -S bench -B bench/build -DCMAKE_BUILD_TYPE=Release > /dev/null
cmake --build bench/build -j2 > /dev/null
ctest --test-dir bench/build --output-on-failure > /dev/null
[ -f "$data/000005.bin" ] || bench/fetch_kitti6.sh "$data"
mkdir -p bench/build/img
OMP_NUM_THREADS=1 taskset -c 0 bench/build/ground_bench bench/build/kitti6.json bench/build/img "$data"/00000[0-5].bin
strip_ms() { sed 's/"ms": [0-9.]*//g' "$1"; }
diff <(strip_ms runs/kitti6_r1.json) <(strip_ms bench/build/kitti6.json)
echo "counts match runs/kitti6_r1.json; this run's timings: bench/build/kitti6.json"
