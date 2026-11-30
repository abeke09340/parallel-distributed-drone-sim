#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT_DIR="${ROOT_DIR}/benchmark_results"
mkdir -p "${OUT_DIR}"

echo "=============================================================="
echo " Distributed Drone Sim — Full Experimental Benchmark Suite"
echo "=============================================================="

if [[ -x "${ROOT_DIR}/build/local_benchmark" ]]; then
    echo "[1/4] Running OpenMP Speedup Curves (1, 2, 4, 8 threads)..."
    "${ROOT_DIR}/build/local_benchmark" \
        --drones 100,500,1000,5000 \
        --threads 1,2,4,8 \
        --steps 500 \
        --csv "${OUT_DIR}/openmp_speedup.csv"
else
    echo "[1/4] Skipping local_benchmark (not built in ./build)."
fi

if command -v mpirun >/dev/null 2>&1; then
    if [[ -x "${ROOT_DIR}/build/migration_test" ]]; then
        echo "[2/4] Running Phase 2 Migration & Zero-Duplicate Test..."
        mpirun --oversubscribe -np 2 "${ROOT_DIR}/build/migration_test" | tee "${OUT_DIR}/migration_latency.log"
    fi
    if [[ -x "${ROOT_DIR}/build/phase3_test" ]]; then
        echo "[3/4] Running Phase 3 Sensor Fusion & Cross-Sector Auction Test..."
        mpirun --oversubscribe -np 2 "${ROOT_DIR}/build/phase3_test" | tee "${OUT_DIR}/phase3_auction.log"
    fi
    if [[ -x "${ROOT_DIR}/build/fault_tolerance_test" ]]; then
        echo "[4/4] Running Phase 4 Split-Brain & Checkpoint Recovery Test..."
        mpirun --oversubscribe -np 2 "${ROOT_DIR}/build/fault_tolerance_test" | tee "${OUT_DIR}/fault_recovery.log"
    fi
else
    echo "mpirun not found — skipping distributed MPI tests."
fi

echo "Done! Benchmark outputs saved in ${OUT_DIR}/"
