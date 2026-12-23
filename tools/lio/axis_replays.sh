#!/usr/bin/env bash
# axis_replays.sh: the lidar-inertial estimator replayed over K107's seven records and the records of the surveys
# that carried a tunnel's axis (r5191, r5112, r5004), by variants (VARIANTS): off_TAG and act_TAG run the binary
# log/tools/replay/replay_lio_TAG (tools/lio/build_replay.sh REVISION) without the loop closure and with it; all
# cores but two at once; then the error of each (tools/lio/closure_replay_error.py) into errors_VARIANT.txt and
# its degenerate stretches (tools/lio/replay_axis_stretches.py) into stretches_VARIANT.txt. RUNS narrows the
# records; EXTRA adds key=value overrides of the estimator's configuration and SUFFIX names their outputs; OUT is
# where the outputs go (log/tools/aos/part2/replays); AXIS_VELOCITY=true gives each replay its record's
# axis_velocity.csv (an outside source's velocity of the body, specification K129; tools/lio/vio_body_velocity.py);
# MAGNETIC_FIELD=true gives each its record's mag.csv (the magnetometer's field, the outside heading of K133). The records lie in the host's heavy data directory
# (DRONE_GAZEBO_HEAVY_DATA_DIR, the container's /datasets) but r3916's, kept in log/tools/replay/r3916; a
# record's truth is its flight's gz_pose.csv, kept under log/tools/. A run that is none of the ten is a record of
# tools/lio/record_axis_flight.sh (aos/part2/records/RUN of the heavy directory, its truth beside it). The goal of
# 2026-12-18, part 2: the base of the axis's sources and their measure.
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/../.." || exit 2
heavy=${DRONE_GAZEBO_HEAVY_DATA_DIR:?the heavy data directory of the host, where the records lie}
: "${VARIANTS:?name the variants, as off_TAG act_TAG}"
out=${OUT:-log/tools/aos/part2/replays}; mkdir -p "$out"
jobs=$(( $(nproc) - 2 ))
list=$out/jobs_$$.txt; : > "$list"
runs=${RUNS:-r4253 r4254 r4258 r4259 r4267 r4268 r3916 r5191 r5112 r5004}
truth_of() {
  case $1 in
    r5191) echo log/tools/scm/stage7/ladder3/flights/r5191/gz_pose.csv ;;
    r5112) echo log/tools/scm/stage7/ladder/flights/r5112/gz_pose.csv ;;
    r5004) echo log/tools/scm/part3/closure/flights/r5004/gz_pose.csv ;;
    r4253|r4254|r4258|r4259|r4267|r4268|r3916) echo "log/tools/gpscl/part5/lidar/runs/$1/gz_pose.csv" ;;
    *) echo "$heavy/aos/part2/records/$1/gz_pose.csv" ;;
  esac
}
for run in $runs; do
  case $run in
    r4253|r4254|r4258|r4259|r5004) record=/datasets/scm/part3/records/$run ;;
    r4267|r4268) record=/datasets/gpscl_part5_lidar_records/$run ;;
    r3916) record=log/tools/replay/r3916 ;;
    r5191) record=/datasets/scm/stage7/records3/r5191 ;;
    r5112) record=/datasets/scm/stage7/records/r5112 ;;
    *) record=/datasets/aos/part2/records/$run
       [ -f "$heavy/aos/part2/records/$run/scans.bin" ] || { echo "no record known for $run" >&2; exit 2; } ;;
  esac
  truth=$(truth_of "$run")
  heading=$(python3 -c "import csv,math; r=next(csv.reader(open('$truth'))); w,x,y,z=map(float,r[4:8]); print(math.pi/2-math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))")
  for variant in $VARIANTS; do
    echo "$run $record $heading $variant" >> "$list"
  done
done
echo "REPLAYS start $(date '+%F %T %z') total $(wc -l < "$list") jobs $jobs"
run_one() {
  read -r run record heading variant <<< "$1"
  mode=${variant%%_*}; binary=log/tools/replay/replay_lio_${variant#*_}
  axis=""; [ "${AXIS_VELOCITY:-}" = true ] && axis="axisvel=$record/axis_velocity.csv"
  [ "${MAGNETIC_FIELD:-}" = true ] && axis="$axis mag=$record/mag.csv"
  DATASETS_DIR=$heavy ./scripts/container_run.sh bash -lc "cd /workspace && $binary $record $heading attitude=$record/attitude.csv baro=$record/baro.csv closure=$mode $axis ${EXTRA:-} out=$out/${run}_$variant${SUFFIX:-}.csv" > "$out/${run}_$variant${SUFFIX:-}.log" 2>&1
  echo "REPLAYS done $run $variant at $(date '+%T')"
}
export -f run_one; export out heavy EXTRA SUFFIX AXIS_VELOCITY MAGNETIC_FIELD
xargs -P "$jobs" -I{} bash -c 'run_one "{}"' < "$list"
for variant in $VARIANTS; do
  for run in $runs; do
    python3 tools/lio/closure_replay_error.py "$(truth_of "$run")" "$out/${run}_$variant${SUFFIX:-}.csv" "$run $variant${SUFFIX:-}"
  done > "$out/errors_$variant${SUFFIX:-}.txt" 2>&1
  for run in $runs; do
    python3 tools/lio/replay_axis_stretches.py "$(truth_of "$run")" "$out/${run}_$variant${SUFFIX:-}.csv" "$run $variant${SUFFIX:-}"
  done > "$out/stretches_$variant${SUFFIX:-}.txt" 2>&1
done
rm -f "$list"
echo "REPLAYS end $(date '+%F %T %z')"
