#!/usr/bin/env bash
# render_flight.sh SCENARIO FIRST_RUN DIRECTORY [RATE]: one flight of a named scenario (point-to-point, light-lost,
# light-failure, low-battery, smoke-blocked, smoke, smoke-rooms, clear on Urban, walking-body, walking-body-oncoming,
# walking-body-side for roadmap item 21's bodies, dark-hall in roadmap item 29's hall, dark-void across it at 12 m (item 31),
# finals on the held-out finals world (item 33), open-sky on the open sky (item 39), survey for the survey mission on
# Urban (item 34: no goal, the frontiers of the memory, home with the map; the stereo set flew its acceptance at a
# factor of 0.8, which the caller's variable gives), survey-building for the same over the start building whole,
# finals-survey and cave-survey for the held-out worlds' surveys (the stereo set's surveys of 2026-11 flew at 0.5);
# the stereo set unless the caller's environment names another: NAVIGATION_SENSOR_PROFILE and CAMERA_PROFILE pass
# through to the flight, as the speed's ceiling does) flown as its ordinary headless flight at a real-time factor of 1.0 (the factor's variable
# passes through to the flight: the stereo set's smoke flights held 0.8, K25; the smoke scenarios are not flown since
# 2026-10-24, specification F4)
# with no window open, through fly_until_valid.sh (two attempts), recording what RViz shows (RENDER_BAG=1); then its
# pictures rendered afterwards into two split files in DIRECTORY, the world on the left and RViz on the right, one per
# view (scripts/render_flight_video.py, at RATE of the wall clock, 1.0 unless given). The RViz view beside the world
# turns with the vehicle as the world's camera does. It is drawn as the vehicle's camera looks, level along the
# vehicle's heading from the vehicle onward, its marker not drawn (the owner's choice of 2026-12-19 for every
# recording); RVIZ_VIEW=behind in the caller's environment draws it from behind the vehicle instead, RVIZ_DISTANCE_M
# metres from it (the picture's scale; scripts/rviz_recording_view.py's when not set). The flight is judged as any
# other (specification A7, A11); the recording is checked as a live one is. Output: log/tools/render_RUN.log.
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/.."
scenario=$1; first=$2; directory=$3; rate=${4:-1.0}
case $scenario in
  point-to-point | light-lost | light-failure | low-battery | smoke-blocked | smoke | smoke-rooms | clear) target="sim-urban-${scenario}-headless" ;;
  # The walking bodies of roadmap item 21 (the replayed world draws the body from the run's record).
  walking-body | walking-body-oncoming | walking-body-side) target="sim-urban-${scenario}-headless" ;;
  dark-hall) target="sim-dark-hall-headless" ;;
  dark-void) target="sim-dark-void-headless" ;;
  survey) target="sim-urban-survey-headless" ;;
  # The urban survey's larger volume (the start building whole, 58 x 42.5 x 18 m) and the held-out worlds' surveys
  # (the goal of 2026-11-05, part 5): the mission's order, nothing of the flight's parameters.
  survey-building)
    target="sim-urban-survey-headless SURVEY_SCENARIO_PATH=drone_city_nav/config/urban_circuit_practice_01_survey_building_scenario.json SURVEY_VOLUME_M=-30,3.5,0,28,46,18"
    export SMOKE_DURATION_S="${SMOKE_DURATION_S:-3600}" ;;
  finals-survey) target="sim-finals-survey-headless"; export SMOKE_DURATION_S="${SMOKE_DURATION_S:-1800}" ;;
  cave-survey) target="sim-cave-survey-headless"; export SMOKE_DURATION_S="${SMOKE_DURATION_S:-1800}" ;;
  # The held-out finals world (roadmap item 33) and the open sky (item 39): the flight's own targets; the factor's
  # variable and the profile's (LOCALIZATION_PROFILE, GNSS_FAULTS, LIGHT_FAULTS) pass through to the flight.
  finals) target="sim-finals-point-to-point-headless" ;;
  # The open sky's mission is 1.6 km on three goals, 1100 s of flight: the series' cap of 900 s ended r2791 at 1105 m.
  open-sky) target="sim-open-sky-point-to-point-headless"; export SMOKE_DURATION_S="${SMOKE_DURATION_S:-2400}" ;;
  *) echo "unknown or set-aside scenario $scenario" >&2; exit 2 ;;
esac
RENDER_BAG=1 ENABLE_RVIZ=true RVIZ_CONFIG_FILE=none ENABLE_LIDAR_DEBUG=true \
  TARGET="$target" ./tools/fly_until_valid.sh "$first" 2 > /dev/null 2>&1
result=$(grep -v END log/tools/fly_until_valid.txt | tail -1)
echo "FLIGHT $result"
case "$result" in *VALID*) ;; *) exit 1;; esac
run=${result%% *}
mkdir -p "$directory"; touch "$directory/.keep"
# The desktop is kept from going idle while the windows draw, as a live recording keeps it.
gnome-session-inhibit --inhibit idle --reason "rendering flight $run" \
  python3 scripts/render_flight_video.py "$run" "$directory" "${scenario}_${run}" "$rate" \
  ${RVIZ_VIEW:+--rviz-view "$RVIZ_VIEW"} ${RVIZ_DISTANCE_M:+--rviz-distance-m "$RVIZ_DISTANCE_M"} \
  > "log/tools/render_${run}.log" 2>&1
status=$?
grep "^RECORDING" "log/tools/render_${run}.log"
exit $status
