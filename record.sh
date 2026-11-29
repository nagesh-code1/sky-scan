#!/usr/bin/env bash
# SKY-SCAN recorder: flies the full mission headless and saves overview + POV frames.
#   bash record.sh            # full mission (until landed)
#   bash record.sh 40         # quick test: stop after 40 s of wall time
# Frames end up in ~/sky_scan_rec/seq/{ov,pov}_00001.png ... (encode with record.ps1).
LIMIT=${1:-0}
WS=$(cd "$(dirname "$0")" && pwd)
REC=~/sky_scan_rec
LOG=$REC/record.log
MAX_WALL=1500                  # hard stop (s) in case something hangs

bash "$WS/src/sky_scan/scripts/stop_sky_scan.sh"
rm -rf "$REC"; mkdir -p "$REC/pov" "$REC/overview" "$REC/seq"
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
export GZ_PARTITION=sky_scan ROS_DOMAIN_ID=88

echo "[record] flying the mission headless and rendering frames (takes a few minutes)..."
ros2 launch sky_scan sky_scan.launch.py headless:=true rviz:=false record:=true > "$LOG" 2>&1 &
PID=$!
START=$(date +%s)
while kill -0 $PID 2>/dev/null; do
  T=$(( $(date +%s) - START ))
  if grep -q MISSION_COMPLETE "$LOG"; then echo "[record] landed - finishing"; sleep 4; break; fi
  if (( LIMIT > 0 && T >= LIMIT )); then echo "[record] test limit reached"; break; fi
  if (( T >= MAX_WALL )); then echo "[record] TIMEOUT"; break; fi
  if (( T % 30 == 0 )); then
    echo "[record] ${T}s  frames: overview=$(ls $REC/overview | wc -l) pov=$(ls $REC/pov | wc -l)  $(grep -o 'state=[A-Z_]*' $LOG | tail -1)"
  fi
  sleep 1
done
bash "$WS/src/sky_scan/scripts/stop_sky_scan.sh"

# Gazebo names frames after the sensor + a counter; re-number them as plain sequences.
python3 - "$REC" <<'EOF'
import os, re, sys
rec = sys.argv[1]
def key(n):
    return [int(t) if t.isdigit() else t for t in re.split(r'(\d+)', n)]
for src, pre in (('overview', 'ov'), ('pov', 'pov')):
    files = sorted((f for f in os.listdir(os.path.join(rec, src)) if f.endswith('.png')), key=key)
    for i, f in enumerate(files, 1):
        os.link(os.path.join(rec, src, f), os.path.join(rec, 'seq', f'{pre}_{i:05d}.png'))
    print(f'[record] {src}: {len(files)} frames')
EOF
grep -o "MISSION_COMPLETE.*" "$LOG" | tail -1
