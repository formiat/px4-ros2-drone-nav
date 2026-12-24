#!/usr/bin/env bash
# recheck_flight.sh RUN...: the mission check run again on kept flights to a point (an inspection is launched as
# one), after the check itself was changed: scripts/validate_drone_nav_headless.py with the arguments the flight's
# own script gives it (scripts/multi_vehicle_sim_runtime.sh, check_headless_run), read from the run's manifest and
# launch arguments. The check's output replaces log/tools/run_RUN.log, which tools/flight_sweep.py reads; the one
# written at the flight is kept beside it as run_RUN.flown.log the first time. The lines that judge the checkout
# (its commit, its cleanness) judge the checkout the check is run from, not the flight's: they were the flight's to
# pass and are to be read in the kept log. Run from a clean tree.
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/.."
if [ $# -lt 1 ]; then
  sed -n '2,9p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
  exit 2
fi
status=0
for run in "$@"; do
  directory=log/runs/$run
  if [ ! -f "$directory/manifest.json" ] || [ ! -f "$directory/ros_launch_args.txt" ]; then
    echo "RECHECK $run: no manifest or launch arguments in $directory"
    status=1
    continue
  fi
  launch_argument() { tr ' ' '\n' < "$directory/ros_launch_args.txt" | grep "^$1:=" | head -n 1 | cut -d= -f2; }
  bounds=$(python3 -c "import json, sys
manifest = json.load(open(sys.argv[1]))
print(','.join(str(value) for value in manifest.get('constrained_route_volume_bounds_m') or []))" "$directory/manifest.json")
  arguments=(--ros-log "$directory/ros_drone_nav.log" --px4-log "$directory/px4_drone_nav.log"
    --mission-type point_to_point --expected-static "$(launch_argument use_static_map)"
    --expected-memory "$(launch_argument enable_obstacle_memory)" --lidar-profile "$(launch_argument lidar_profile)"
    --enable-lidar-debug "$(launch_argument enable_lidar_debug)" --runtime-manifest "$directory/manifest.json"
    --mission-check --require-persistent-3d-acceptance)
  if [ -n "$bounds" ]; then
    arguments+=(--require-observed-3d-route-volume-crossing "--observed-3d-route-volume-bounds-m=$bounds")
  fi
  [ -f "log/tools/run_$run.log" ] && [ ! -f "log/tools/run_$run.flown.log" ] &&
    cp "log/tools/run_$run.log" "log/tools/run_$run.flown.log"
  python3 scripts/validate_drone_nav_headless.py "${arguments[@]}" > "log/tools/run_$run.log" 2>&1
  echo "RECHECK $run: exit $? ($(grep -c '^FAIL: ' "log/tools/run_$run.log") failing lines)"
done
exit $status
