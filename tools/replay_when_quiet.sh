#!/usr/bin/env bash
# replay_when_quiet.sh RUN|DIR [RATE]: tools/replay_stack.sh's replay taken on a host whose CPU and GPU nobody else
# loads, for a reading of the planner's tick (a replay beside another load reads the tick up to a third longer and
# the camera estimator's pose outside its bound, with nothing wrong in the code). Waits for 90 s with the processes
# outside the containers under one CPU together and no foreign process on the GPU, replays, and keeps the replay
# only if both stayed so (the CPU's p95 over the 5 s samples at most 150 percent, no sample with a foreign GPU
# process); otherwise waits and replays again, ATTEMPTS times at most (8). Prints one line an attempt: the host's
# load, the pose's line of compare.txt and the tick's p50 and p95; the samples go to quiet_watch.txt beside the
# replay's outputs. Status: the kept replay's own; 3 when no attempt was quiet.
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
record=$1; rate=${2:-}
run=$(basename "$record"); out=log/tools/replay/$run/stack
cpu() { ps -eo pcpu,comm,cgroup --no-headers | awk '$3 !~ /docker/ && $2 != "ps" && $1 > 20 {s += $1} END {printf "%.0f\n", s}'; }
gpu() { nvidia-smi --query-compute-apps=name --format=csv,noheader 2> /dev/null | grep -vc "/workspace/install"; }
echo "QUIET start $(date '+%F %T') record $run attempts ${ATTEMPTS:-8}"
for attempt in $(seq 1 "${ATTEMPTS:-8}"); do
  quiet=0; waited=0
  while [[ $quiet -lt 18 ]]; do
    if [[ $(cpu) -le 100 && $(gpu) -eq 0 ]]; then quiet=$((quiet + 1)); else quiet=0; fi
    sleep 5; waited=$((waited + 5))
    [[ $((waited % 600)) -eq 0 ]] &&
      echo "QUIET $run attempt $attempt: waiting ${waited} s (cpu $(cpu) percent, foreign gpu processes $(gpu)) $(date '+%T')"
  done
  watch=$(mktemp)
  # shellcheck disable=SC2086
  ./tools/replay_stack.sh "$record" $rate > "$watch.out" 2>&1 &
  pid=$!
  while kill -0 "$pid" 2> /dev/null; do echo "$(cpu) $(gpu)" >> "$watch"; sleep 5; done
  wait "$pid"; status=$?
  mv "$watch" "$out/quiet_watch.txt"; mv "$watch.out" "$out/quiet_replay.out"
  p95=$(awk '{print $1}' "$out/quiet_watch.txt" | sort -n | awk '{a[NR] = $1} END {i = int(NR * 0.95); if (i < 1) i = 1; print a[i]}')
  foreign=$(awk '$2 > 0' "$out/quiet_watch.txt" | wc -l)
  line="$run attempt $attempt exit=$status cpu p95 $p95 percent, samples with a foreign gpu process $foreign"
  line="$line | $(grep -m1 'odometry/pose:' "$out/compare.txt" | cut -c1-100)"
  line="$line | $(grep PRODUCTION_MPPI_SUMMARY "$out/ros_replay.log" | tail -n 1 |
    grep -o 'ticks=[0-9]* runtime_p50=[0-9.]* runtime_p95=[0-9.]*') $(date '+%T')"
  if [[ $p95 -le 150 && $foreign -eq 0 ]]; then
    echo "QUIET kept: $line"
    exit "$status"
  fi
  echo "QUIET disturbed: $line"
done
exit 3
