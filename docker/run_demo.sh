#!/bin/bash
# Entry point: start a ROS master on a private port and run the headless Air-FAR mission.
# Env: MAP (factory), GOALS ("x,y,z;x,y,z"), START ("x,y,z"), AIRFAR_CONFIG (outdoor*|default),
#      LOCAL_CONFIG (indoor|outdoor), GOAL_TIMEOUT (s), ROS_PORT (11549), STALL_RECOVERY (nudge*|resend),
#      DEMO_LOG (full roslaunch log, default /tmp/demo.log; point it into a mounted dir to keep it)
set -e
source /ws/aade/devel/setup.bash
source /ws/airfar/devel/setup.bash --extend
MAP=${MAP:-factory}
MAPFILE=/maps/$MAP/map.ply
if [ ! -f "$MAPFILE" ]; then /opt/airfar_docker/fetch_map.sh "$MAP" /maps; fi
START=${START:-0,0,1.5}
IFS=, read SX SY SZ <<< "$START"
export ROS_MASTER_URI=http://localhost:${ROS_PORT:-11549}
echo "[demo] map=$MAP start=($SX,$SY,$SZ) goals=${GOALS:-100,47,3} airfar_config=${AIRFAR_CONFIG:-outdoor} host_load: $(cat /proc/loadavg)"
roslaunch -p ${ROS_PORT:-11549} /opt/airfar_docker/demo.launch map_file:=$MAPFILE \
  vehicleX:=$SX vehicleY:=$SY vehicleZ:=$SZ goals:="${GOALS:-100,47,3}" \
  airfar_config:=${AIRFAR_CONFIG:-outdoor} config:=${LOCAL_CONFIG:-outdoor} goal_timeout:=${GOAL_TIMEOUT:-600} stall_recovery:=${STALL_RECOVERY:-nudge} 2>&1 \
  | tee ${DEMO_LOG:-/tmp/demo.log} | grep --line-buffered -E "^\[demo\]|lidar_sim|ERROR|Error|died|DPMaster: Navigation graph|REQUIRED"
grep -q "\[demo\] RESULT: PASS" ${DEMO_LOG:-/tmp/demo.log}
