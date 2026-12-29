#!/bin/bash
# Compare CPU and GPU speed. Run it after jetson/build.sh, on an idle board.
# Prints the results and saves them to build-jetson/benchmark.txt.
#   RUNS=3 jetson/benchmark.sh
set -euo pipefail
cd "$(dirname "$0")/../build-jetson"
runs=${RUNS:-3}

bench() {  # worlds robots cpu_steps gpu_steps
    for _ in $(seq "$runs"); do
        timeout 120 ./sim2d_bench "$1" "$2" "$3" "$2" || echo "CPU run failed"
        timeout 120 ./sim2d_bench "$1" "$2" "$4" "$2" --gpu || echo "GPU run failed"
    done
}

{
    date
    echo "load before: $(cat /proc/loadavg)"
    bench 1    300  2000 20000
    bench 64   300  200  5000
    bench 1024 100  50   3000
    bench 1024 300  20   1500
    bench 4096 32   30   3000
    bench 256  900  20   1500
    bench 64   2000 20   1500
    echo "load after: $(cat /proc/loadavg)"
} 2>&1 | tee benchmark.txt
