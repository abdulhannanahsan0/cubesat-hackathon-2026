#!/bin/sh
# Tasks 8, 9, 10 on one log (default: regenerate and use the synthetic flight).
#   ./run_all.sh                      synthetic validation run
#   ./run_all.sh logs/ADCS000.CSV     a real flight log copied off the OBC SD card
set -e
cd "$(dirname "$0")"
LOG="${1:-logs/sim_flight.csv}"
[ "$LOG" = "logs/sim_flight.csv" ] && python3 tools/sim_flight.py logs/sim_flight.csv
python3 task8_drift.py   "$LOG" > /dev/null
python3 task9_fusion.py  "$LOG" > /dev/null
python3 task10_rate_kf.py "$LOG" > /dev/null
echo "reports: results/task8/task8_report.md results/task9/task9_report.md results/task10/task10_report.md"
