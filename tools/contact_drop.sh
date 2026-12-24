#!/usr/bin/env bash
# contact_drop.sh WORLD_SDF X Y Z YAW [ROLL PITCH [MODEL]]: what the physics reports when the vehicle's model is set
# down at a place, with no flight (specification A9: the crash judge reads a landing by the contact's normals).
# Run inside the container (`./scripts/container_run.sh bash -lc "tools/contact_drop.sh ..."`), after a build and
# a flight's preparation have left the vehicle's models under build/gazebo_drone_nav/models. The simulator's
# server alone is started on the world (no autopilot, no stack), the model (x500_lidar_3d unless named) is
# created at the pose in the world's own frame, falls the last centimetres and rests; sixty messages of the
# contact system (`/drone_city_nav/drone_contacts`) are written as text to log/tools/contact_drop/ and read by
# tools/contact_normals.py: how many normals stand off the vertical, and where. The server runs under `timeout`
# and is asked to stop when the messages are in.
set +u
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 2
if [ $# -lt 5 ]; then
  sed -n '2,10p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
  exit 2
fi
world=$1; x=$2; y=$3; z=$4; yaw=$5; roll=${6:-0}; pitch=${7:-0}; model=${8:-x500_lidar_3d}
source /opt/ros/jazzy/setup.bash
source install/setup.bash
name=$(grep -o '<world name="[^"]*"' "$world" | head -n 1 | cut -d'"' -f2)
out=log/tools/contact_drop
mkdir -p "$out"
tag="${name}_${x}_${y}_${roll}_${pitch}"
root=$(pwd)
export GZ_IP=127.0.0.1
export GZ_SIM_RESOURCE_PATH="$root/build/gazebo_drone_nav/models:$root/build/gazebo_drone_nav/worlds:$root/$(dirname "$world")"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$root/install/drone_city_nav/lib:$root/external/PX4-Autopilot/build/px4_sitl_default/src/modules/simulation/gz_plugins"
export GZ_SIM_SERVER_CONFIG_PATH="$root/external/PX4-Autopilot/src/modules/simulation/gz_bridge/server.config"
orientation=$(python3 -c "
import math
r, p, y = $roll, $pitch, $yaw
cr, sr, cp, sp, cy, sy = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2), math.cos(y / 2), math.sin(y / 2)
print(f'x: {sr * cp * cy - cr * sp * sy} y: {cr * sp * cy + sr * cp * sy} z: {cr * cp * sy - sr * sp * cy} w: {cr * cp * cy + sr * sp * sy}')")
echo "CONTACT_DROP start $(date '+%T') world $name pose $x $y $z yaw $yaw roll $roll pitch $pitch model $model"
timeout -k 5 60 gz sim --verbose=1 -s -r --headless-rendering --iterations 20000 "$world" > "$out/gz_$tag.log" 2>&1 &
for second in $(seq 1 45); do
  gz service -l 2>/dev/null | grep -q "/world/$name/create" && break
  sleep 1
done
timeout 40 gz topic -e -t /drone_city_nav/drone_contacts -n 60 > "$out/contacts_$tag.txt" 2>&1 &
sleep 1
gz service -s "/world/$name/create" --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 20000 \
  --req "sdf_filename: \"$model/model.sdf\" name: \"${model}_0\" pose: {position: {x: $x y: $y z: $z} orientation: {$orientation}}" > /dev/null
wait %2 2> /dev/null
gz service -s /server_control --reqtype gz.msgs.ServerControl --reptype gz.msgs.Boolean --timeout 5000 --req 'stop: true' > /dev/null 2>&1
wait
python3 tools/contact_normals.py "$out/contacts_$tag.txt"
echo "CONTACT_DROP end $(date '+%T')"
