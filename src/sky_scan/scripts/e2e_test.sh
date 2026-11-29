#!/usr/bin/env bash
# SKY-SCAN end-to-end test: runs the full mission headless and checks the result.
#   bash src/sky_scan/scripts/e2e_test.sh [timeout_seconds]
# PASS requires: takeoff, every waypoint reached (none skipped), landed on the pad,
# no lidar return closer than the drone body (no collision).
TIMEOUT=${1:-600}
WS=$(cd "$(dirname "$0")/../../.." && pwd)
LOG_DIR="$WS/test_logs"
LOG="$LOG_DIR/e2e_$(date +%Y%m%d_%H%M%S).log"
mkdir -p "$LOG_DIR"
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"

# Private channels + only ever stop SKY-SCAN's own processes (other sims stay untouched).
export GZ_PARTITION=sky_scan ROS_DOMAIN_ID=88
stop_sky_scan() { bash "$WS/src/sky_scan/scripts/stop_sky_scan.sh"; }
stop_sky_scan
echo "SKY-SCAN e2e test, log: $LOG (timeout ${TIMEOUT}s)"
ros2 launch sky_scan sky_scan.launch.py headless:=true rviz:=false > "$LOG" 2>&1 &
LAUNCH_PID=$!

START=$(date +%s)
while true; do
  if grep -q "MISSION_COMPLETE" "$LOG"; then break; fi
  if ! kill -0 $LAUNCH_PID 2>/dev/null; then echo "launch exited early"; break; fi
  if (( $(date +%s) - START > TIMEOUT )); then echo "TIMEOUT"; break; fi
  sleep 5
done
WALL=$(( $(date +%s) - START ))

stop_sky_scan

echo "---- mission events ----"
grep -E "Sensors OK|TAKEOFF|cruise altitude|WAYPOINT|timed out|blocked|RETURN_HOME|LAND|MISSION_COMPLETE|ERROR|Traceback" "$LOG" \
  | sed -E 's/^\[[^]]*\] \[INFO\] \[[0-9.]*\] \[sky_scan_mission\]: //' | uniq | head -60
echo "wall time: ${WALL}s"

RESULT=$(grep -o "MISSION_COMPLETE.*" "$LOG" | tail -1)
fail() { echo "E2E FAIL: $1"; exit 1; }
[ -n "$RESULT" ] || fail "mission did not complete"
N_WP=$(echo "$RESULT" | sed -E 's/.*waypoints_reached=([0-9]+)\/([0-9]+).*/\1 \2/')
read REACHED TOTAL <<< "$N_WP"
[ "$REACHED" = "$TOTAL" ] || fail "only $REACHED/$TOTAL waypoints reached"
echo "$RESULT" | grep -q "skipped=\[\]" || fail "waypoints skipped"
CLEAR=$(echo "$RESULT" | sed -E 's/.*min_clearance=([0-9.]+)m.*/\1/')
awk -v c="$CLEAR" 'BEGIN{exit !(c > 0.40)}' || fail "min clearance ${CLEAR} m <= 0.40 m (collision risk)"
OFF=$(echo "$RESULT" | sed -E 's/.*pad_offset=([0-9.]+)m.*/\1/')
awk -v o="$OFF" 'BEGIN{exit !(o < 0.6)}' || fail "landed ${OFF} m off the pad"
echo "E2E PASS: $RESULT"
