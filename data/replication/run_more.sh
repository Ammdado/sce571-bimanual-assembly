#!/bin/sh
# Added 2026-12-06: two tilt pairs whose arm postures at the start of the experiment differ most from (0, 0)
# (61 and 68 deg in some joint); (45, -45) and (90, -90) end in the same posture as (0, 0) after the button move.
# One process per set and tilt pair. Run from the repo folder:  sh data/replication/run_more.sh
for t in "-90 -45" "45 90"; do
  for s in 1 2 3; do
    tag=$(echo $t | tr ' ' '_')_set$s
    python checks/replication_experiment.py --sets $s --tilts $t --summary data/replication/summary_$tag.csv > data/replication/log_$tag.txt 2>&1 &
  done
done
wait
# Each process writes summary_<tilts>.csv; these were merged into summary.csv (sorted by set and tilts) and removed.
