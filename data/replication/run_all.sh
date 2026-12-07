#!/bin/sh
# Runs the replication experiment (checks/replication_experiment.py) for Lee's sets 1-3 at four tilt pairs,
# one process per tilt pair. Run from the repo folder:  sh data/replication/run_all.sh
for t in "0 0" "45 -45" "-45 90" "90 -90"; do
  tag=$(echo $t | tr ' ' '_')
  python checks/replication_experiment.py --sets 1 2 3 --tilts $t --summary data/replication/summary_$tag.csv > data/replication/log_$tag.txt 2>&1 &
done
wait
# Each process writes summary_<tilts>.csv; these were merged into summary.csv (sorted by set and tilts) and removed.
