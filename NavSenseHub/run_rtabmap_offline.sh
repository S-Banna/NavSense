#!/usr/bin/env bash
# run_rtabmap_offline.sh <session_dir>
#
# Runs INSIDE the ROS 2 environment (WSL). Started by run_rtabmap.py, which passes Linux paths and these env vars:
#   NAVSENSE_SETUP  ROS setup.bash          NAVSENSE_WS    colcon workspace
#   NAVSENSE_MAPS   scratch dir for the DB  RTABMAP_ARGS   extra rtabmap node args (e.g. "--Rtabmap/DetectionRate 2")
#   NAVSENSE_WHEEL_CAL  wheel calibration JSON
#   REPLAY_ARGS     extra args for session_replay          RTABMAP_VIZ    1 = open rtabmap_viz (needs WSLg)
#
# Output: <session>/slam/rtabmap/map.db (+ rtabmap.log)
# Stop:   run_rtabmap.py --stop  (creates <out>/stop and sends SIGINT to the ROS processes; this script notices
#         within a second and finishes cleanly). Ctrl+C also works when this is run by hand.

# Job control ON: background jobs get their own process group and DEFAULT signal handling. Without it, background
# jobs of a non-interactive shell start with SIGINT ignored and cannot be stopped cleanly.
set -m

S="${1:?usage: run_rtabmap_offline.sh <session_dir>}"
OUT="$S/slam/rtabmap"
NAME="$(basename "$S")"
MAPS="${NAVSENSE_MAPS:-$HOME/maps}"
WORKDB="$MAPS/navsense_${NAME}.db"     # build on the WSL disk (SQLite on /mnt/c is slow), copy to the session at the end
mkdir -p "$OUT" "$MAPS" || exit 3
rm -f "$OUT/stop"

source "${NAVSENSE_SETUP:-/opt/ros/jazzy/setup.bash}" || { echo "[error] cannot source the ROS setup"; exit 3; }
source "${NAVSENSE_WS:-$HOME/navsense_ws}/install/setup.bash" || { echo "[error] cannot source the workspace"; exit 3; }

RT_PID=""; RP_PID=""; FUSION_PID=""; STOPPING=0; RP_RC=""

stopped() { [ $STOPPING -eq 1 ] || [ -e "$OUT/stop" ]; }
on_stop() { STOPPING=1; echo "[stop] requested (signal)"; }
trap on_stop INT TERM

wait_gone() {            # wait_gone <pid> <seconds>: 0 if the process is gone in time
  for _ in $(seq 1 "$2"); do kill -0 "$1" 2>/dev/null || return 0; sleep 1; done
  return 1
}

stop_replay() {
  [ -n "$RP_PID" ] && kill -0 "$RP_PID" 2>/dev/null || return 0
  [ -e "$OUT/stop" ] || kill -INT "$RP_PID" 2>/dev/null
  wait_gone "$RP_PID" 20 || { echo "[warn] replay did not exit: killing"; kill -KILL -- "-$RP_PID" 2>/dev/null; }
}

stop_rtabmap() {
  [ -n "$RT_PID" ] && kill -0 "$RT_PID" 2>/dev/null || return 0
  # run_rtabmap.py --stop has already sent SIGINT (it creates the stop file first); a SECOND SIGINT would make
  # ros2 launch escalate to SIGTERM/SIGKILL before the database is written.
  [ -e "$OUT/stop" ] || kill -INT "$RT_PID" 2>/dev/null
  if ! wait_gone "$RT_PID" 120; then
    echo "[warn] rtabmap did not exit within 120 s: terminating (the map may be incomplete)"
    kill -TERM -- "-$RT_PID" 2>/dev/null; sleep 3; kill -KILL -- "-$RT_PID" 2>/dev/null
  fi
}

stop_fusion() {
  [ -n "$FUSION_PID" ] && kill -0 "$FUSION_PID" 2>/dev/null || return 0
  [ -e "$OUT/stop" ] || kill -INT "$FUSION_PID" 2>/dev/null
  wait_gone "$FUSION_PID" 30 || {
    echo "[warn] localization launch did not exit: killing"
    kill -KILL -- "-$FUSION_PID" 2>/dev/null
  }
}

VIZ=false
if [ "${RTABMAP_VIZ:-0}" = "1" ]; then
  if [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; then VIZ=true
  else echo "[warn] no DISPLAY/WAYLAND_DISPLAY (WSLg): running without rtabmap_viz"; fi
fi

rm -f "$WORKDB"

if [ -z "${NAVSENSE_WHEEL_CAL:-}" ] || [ ! -f "$NAVSENSE_WHEEL_CAL" ]; then
  echo "[error] wheel calibration JSON is missing: ${NAVSENSE_WHEEL_CAL:-not configured}"
  exit 3
fi

echo "[localization] starting wheel odometry and robot_localization"
ros2 launch navsense_fusion offline_localization.launch.py \
  wheel_calibration_file:="$NAVSENSE_WHEEL_CAL" \
  > >(sed -u 's/^/[localization] /' | tee "$OUT/localization.log") 2>&1 &
FUSION_PID=$!

FUSION_READY=0
for _ in $(seq 1 60); do
  stopped && break
  kill -0 "$FUSION_PID" 2>/dev/null || {
    echo "[error] localization launch exited during start-up (see $OUT/localization.log)"
    break
  }
  if timeout 5 ros2 node list 2>/dev/null | grep -q "ekf_filter_node"; then
    FUSION_READY=1
    break
  fi
  sleep 1
done
if [ $FUSION_READY -eq 0 ] && ! stopped; then
  echo "[error] localization did not come up; if ROS graph calls hang, run 'ros2 daemon start' in WSL"
  stop_fusion
  exit 2
fi

if ! stopped; then
  echo "[rtabmap] starting (external odometry: /odometry/filtered, db: $WORKDB, viz: $VIZ)"
  ros2 launch rtabmap_launch rtabmap.launch.py \
    rtabmap_args:="--delete_db_on_start ${RTABMAP_ARGS:-}" \
    rgb_topic:=/camera/image_raw depth_topic:=/camera/depth/image_raw \
    camera_info_topic:=/camera/camera_info frame_id:=base_link \
    visual_odometry:=false odom_topic:=/odometry/filtered \
    use_sim_time:=true approx_sync:=true qos:=1 database_path:="$WORKDB" \
    rtabmap_viz:="$VIZ" rviz:=false \
    > >(sed -u 's/^/[rtabmap] /' | tee "$OUT/rtabmap.log") 2>&1 &
  RT_PID=$!
fi

# self-check: bit 2 of SigIgn is SIGINT. If set, graceful shutdown cannot work.
sleep 1
if [ -r "/proc/$RT_PID/status" ]; then
  IGN="$(awk '/^SigIgn/{print $2}' "/proc/$RT_PID/status")"
  [ -n "$IGN" ] && [ $(( 0x$IGN & 2 )) -ne 0 ] && echo "[warn] SIGINT is ignored by the ROS launch process: a clean stop will not work"
fi

READY=0
for _ in $(seq 1 60); do
  stopped && break
  kill -0 "$RT_PID" 2>/dev/null || { echo "[error] rtabmap exited during start-up (see $OUT/rtabmap.log)"; break; }
  if timeout 5 ros2 node list 2>/dev/null | grep -q "rtabmap"; then READY=1; break; fi
  sleep 1
done
if [ $READY -eq 0 ] && ! stopped; then
  echo "[error] rtabmap did not come up"
  stop_rtabmap; exit 2
fi

if ! stopped; then
  echo "[replay] starting"
  # REPLAY_ARGS is intentionally unquoted (word-splitting)
  ros2 run navsense_fusion session_replay --ros-args \
    -p session_dir:="$S" -p use_sim_time:=false ${REPLAY_ARGS:-} \
    > >(sed -u 's/^/[replay] /' | tee "$OUT/replay.log") 2>&1 &
  RP_PID=$!
  # poll instead of `wait`: a stop request (stop file or signal) is noticed within a second
  while kill -0 "$RP_PID" 2>/dev/null; do
    stopped && break
    sleep 1
  done
  if stopped; then STOPPING=1; stop_replay; else wait "$RP_PID"; RP_RC=$?; fi
fi

if ! stopped; then
  echo "[replay] ended (rc ${RP_RC:-?}): letting RTAB-Map drain for 15 s"
  for _ in $(seq 1 15); do stopped && break; sleep 1; done
fi
stopped && STOPPING=1

stop_rtabmap           # SIGINT: RTAB-Map closes and writes the database
stop_fusion
rm -f "$OUT/stop"

if [ $STOPPING -eq 0 ] && [ -n "$RP_RC" ] && [ "$RP_RC" -ne 0 ]; then
  echo "[error] session replay exited with code $RP_RC; keeping any previous map unchanged"
  exit 2
fi

if [ -s "$WORKDB" ]; then
  cp -f "$WORKDB" "$OUT/map.db" || { echo "[error] could not copy the database into the session"; exit 2; }
  echo "[ok] map saved: $OUT/map.db ($(du -h "$OUT/map.db" | cut -f1))"
else
  echo "[error] no database was written"; exit 2
fi
[ $STOPPING -eq 1 ] && exit 130
exit 0