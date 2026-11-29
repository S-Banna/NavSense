#!/usr/bin/env bash
# run_rtabmap_offline.sh <session_dir>
#
# Runs INSIDE the ROS 2 environment (WSL). Started by run_rtabmap.py, which passes Linux paths and these env vars:
#   NAVSENSE_SETUP  ROS setup.bash          NAVSENSE_WS    colcon workspace
#   NAVSENSE_MAPS   scratch dir for the DB  RTABMAP_ARGS   extra rtabmap node args (e.g. "--Rtabmap/DetectionRate 2")
#   REPLAY_ARGS     extra args appended to the replay node's --ros-args (e.g. "-p rate:=0.5")
#
# Output: <session>/slam/rtabmap/map.db  (+ rtabmap.log, run.pid while running)
# Stop cleanly with: kill -INT $(cat <session>/slam/rtabmap/run.pid)   (run_rtabmap.py --stop does this)

# Job control ON: every background job gets its own process group and DEFAULT signal handling.
# Without this, background jobs of a non-interactive shell start with SIGINT ignored and can't be stopped cleanly.
set -m

S="${1:?usage: run_rtabmap_offline.sh <session_dir>}"
OUT="$S/slam/rtabmap"
NAME="$(basename "$S")"
MAPS="${NAVSENSE_MAPS:-$HOME/maps}"
WORKDB="$MAPS/navsense_${NAME}.db"     # build on the WSL disk (SQLite on /mnt/c is slow), copy to the session at the end
mkdir -p "$OUT" "$MAPS" || exit 3
echo $$ > "$OUT/run.pid"

source "${NAVSENSE_SETUP:-/opt/ros/jazzy/setup.bash}" || { echo "[error] cannot source the ROS setup"; exit 3; }
source "${NAVSENSE_WS:-$HOME/navsense_ws}/install/setup.bash" || { echo "[error] cannot source the workspace"; exit 3; }

RT_PID=""; RP_PID=""; STOPPING=0; RP_RC=""

stop_rtabmap() {
  [ -n "$RT_PID" ] || return 0
  kill -INT "$RT_PID" 2>/dev/null
  for _ in $(seq 1 90); do
    kill -0 "$RT_PID" 2>/dev/null || return 0
    sleep 1
  done
  echo "[warn] rtabmap did not exit within 90 s: terminating"
  kill -TERM -- "-$RT_PID" 2>/dev/null; sleep 3; kill -KILL -- "-$RT_PID" 2>/dev/null
}

on_stop() {
  STOPPING=1
  echo "[stop] requested: stopping the replay, then letting RTAB-Map write the database"
  [ -n "$RP_PID" ] && kill -INT "$RP_PID" 2>/dev/null
  trap - INT TERM
}
trap on_stop INT TERM

rm -f "$WORKDB"
echo "[rtabmap] starting (db: $WORKDB)"
ros2 launch rtabmap_launch rtabmap.launch.py \
  rtabmap_args:="--delete_db_on_start ${RTABMAP_ARGS:-}" \
  rgb_topic:=/camera/image_raw depth_topic:=/camera/depth/image_raw \
  camera_info_topic:=/camera/camera_info frame_id:=base_link \
  approx_sync:=false qos:=1 database_path:="$WORKDB" \
  rtabmap_viz:=false rviz:=false \
  > >(sed -u 's/^/[rtabmap] /' | tee "$OUT/rtabmap.log") 2>&1 &
RT_PID=$!

# wait until the rtabmap node is visible (up to 60 s) before frames start flowing
READY=0
for _ in $(seq 1 60); do
  [ $STOPPING -eq 1 ] && break
  kill -0 "$RT_PID" 2>/dev/null || { echo "[error] rtabmap exited during start-up (see $OUT/rtabmap.log)"; break; }
  if timeout 5 ros2 node list 2>/dev/null | grep -q "rtabmap"; then READY=1; break; fi
  sleep 1
done
if [ $READY -eq 0 ] && [ $STOPPING -eq 0 ]; then
  echo "[error] rtabmap did not come up"
  stop_rtabmap; rm -f "$OUT/run.pid"; exit 2
fi

if [ $STOPPING -eq 0 ]; then
  echo "[replay] starting"
  # REPLAY_ARGS is intentionally unquoted (word-splitting)
  ros2 run navsense_bridge replay --ros-args \
    -p rgb_dir:="$S/mav0/cam0/data" -p depth_dir:="$S/depth" \
    -p orbslam_yaml:="$S/orbslam3_phone.yaml" ${REPLAY_ARGS:-} \
    > >(sed -u 's/^/[replay] /') 2>&1 &
  RP_PID=$!
  wait "$RP_PID"; RP_RC=$?
  [ $STOPPING -eq 1 ] && wait "$RP_PID" 2>/dev/null     # the trap interrupts the first wait: let the node actually exit
fi

if [ $STOPPING -eq 0 ]; then
  echo "[done] replay finished (rc $RP_RC): letting RTAB-Map drain for 15 s"
  for _ in $(seq 1 15); do [ $STOPPING -eq 1 ] && break; sleep 1; done
fi

stop_rtabmap          # SIGINT: RTAB-Map closes and writes the database
rm -f "$OUT/run.pid"

if [ -s "$WORKDB" ]; then
  cp -f "$WORKDB" "$OUT/map.db" || { echo "[error] could not copy the database into the session"; exit 2; }
  echo "[ok] map saved: $OUT/map.db ($(du -h "$OUT/map.db" | cut -f1))"
else
  echo "[error] no database was written"; exit 2
fi
[ "${RP_RC:-0}" -ne 0 ] && [ $STOPPING -eq 0 ] && echo "[warn] the replay node exited with code $RP_RC"
[ $STOPPING -eq 1 ] && exit 130
exit 0