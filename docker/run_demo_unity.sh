#!/bin/bash
# Entry point of the GPU (Unity) variant: Xvfb display, Unity factory player through VirtualGL/EGL
# on the NVIDIA GPU, then the same headless Air-FAR mission as run_demo.sh.
# Env: GOALS, START, AIRFAR_CONFIG, LOCAL_CONFIG, GOAL_TIMEOUT, ROS_PORT, DEMO_LOG (as run_demo.sh),
#      UNITY_GL=vgl|mesa, UNITY_ARGS, UNITY_LOG (default /tmp/unity.log), UNITY_WAIT (s, default 60)
set -e
source /ws/aade/devel/setup.bash
source /ws/airfar/devel/setup.bash --extend
START=${START:-0,0,1.5}
IFS=, read SX SY SZ <<< "$START"
export ROS_MASTER_URI=http://localhost:${ROS_PORT:-11549}
export DISPLAY=:${XDISPLAY:-77}
Xvfb $DISPLAY -screen 0 1280x720x24 -nolisten tcp >/tmp/xvfb.log 2>&1 &
sleep 2
UNITY_LOG=${UNITY_LOG:-/tmp/unity.log}
EXE=/unity/factory/environment/factory.x86_64
if [ "${UNITY_GL:-vgl}" = vgl ]; then
  PREFIX="vglrun -d ${VGL_DEVICE:-egl}"
  echo "[demo] GPU: $(nvidia-smi --query-gpu=name,driver_version --format=csv,noheader 2>/dev/null)"
  vglrun -d ${VGL_DEVICE:-egl} glxinfo -B 2>/dev/null | grep -E "OpenGL (renderer|version)" | sed 's/^/[demo] vgl /'
else
  PREFIX=""
  glxinfo -B 2>/dev/null | grep -E "OpenGL renderer" | sed 's/^/[demo] mesa /'
fi
echo "[demo] map=factory (Unity) start=($SX,$SY,$SZ) goals=${GOALS:-100,47,3} airfar_config=${AIRFAR_CONFIG:-outdoor} host_load: $(cat /proc/loadavg)"
roslaunch -p ${ROS_PORT:-11549} /opt/airfar_docker/demo_unity.launch \
  vehicleX:=$SX vehicleY:=$SY vehicleZ:=$SZ goals:="${GOALS:-100,47,3}" \
  airfar_config:=${AIRFAR_CONFIG:-outdoor} config:=${LOCAL_CONFIG:-outdoor} goal_timeout:=${GOAL_TIMEOUT:-600} stall_recovery:=${STALL_RECOVERY:-nudge} \
  > ${DEMO_LOG:-/tmp/demo.log} 2>&1 &
LPID=$!
# Unity (re)connects to the endpoint by itself; start it once the endpoint is up.
sleep 8
$PREFIX $EXE -logFile $UNITY_LOG -screen-width 640 -screen-height 360 -screen-fullscreen 0 ${UNITY_ARGS} >/dev/null 2>&1 &
UPID=$!
( tail -n +1 --pid=$LPID -f ${DEMO_LOG:-/tmp/demo.log} 2>/dev/null \
  | grep --line-buffered -E "^\[demo\]|lidar_sim|ERROR|Error|died|DPMaster: Navigation graph|REQUIRED|Connection from" ) &
wait $LPID || true
kill $UPID 2>/dev/null || true; sleep 1; kill -9 $UPID 2>/dev/null || true
grep -E "Renderer:|Version:  |GfxDevice|Vulkan|OpenGL" $UNITY_LOG 2>/dev/null | head -5 | sed 's/^/[unity] /'
grep -q "\[demo\] RESULT: PASS" ${DEMO_LOG:-/tmp/demo.log}
