#!/bin/sh
# Task 5 one-shot demo: regenerate the C table, build the flight scheduler for
# the host, run the scripted scenario, and analyse the result at the "ground".
set -e
cd "$(dirname "$0")"
python3 tools/gen_param_db.py
make -C host -s
host/hk_host_sim host/scenario.txt results/run
python3 ground/analyze_run.py results/run > /dev/null
echo "results: results/run/tc_log.txt  rates_table.md  acq_rate.png  decoded_samples.csv"
