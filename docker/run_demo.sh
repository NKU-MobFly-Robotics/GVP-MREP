#!/bin/bash
# Headless GVP-MREP trials in the authors' Gazebo/RotorS mazes, compared with Table I of the paper.
#   WORLD=maze4 DRONES=3 TRIALS=1 LIMIT=140 VIS_MODE=false RENDER=auto OUT_DIR=<dir>
source /opt/ros/noetic/setup.bash
source /rotors_ws/devel/setup.bash
source /gvp_ws/devel/setup.bash --extend
HERE=$(cd "$(dirname "$0")" && pwd)
WORLD=${WORLD:-maze4}
DRONES=${DRONES:-3}
TRIALS=${TRIALS:-1}
VIS_MODE=${VIS_MODE:-false}
if [ "$WORLD" = maze3 ]; then LIMIT=${LIMIT:-300}; else LIMIT=${LIMIT:-140}; fi
OUT=${OUT_DIR:-$(mktemp -d)}
export ROS_MASTER_URI=http://localhost:11311
export ROS_LOG_DIR="$OUT/roslog" GAZEBO_MODEL_DATABASE_URI=""
mkdir -p "$OUT"

RENDER=${RENDER:-auto}
if [ "$RENDER" = auto ]; then
  if [ -e /usr/lib/x86_64-linux-gnu/libEGL_nvidia.so.0 ]; then RENDER=gpu; else RENDER=cpu; fi
fi
export DISPLAY=:99
Xvfb :99 -screen 0 1280x1024x24 +extension GLX > "$OUT/xvfb.log" 2>&1 &
XVFB=$!
sleep 2
PREFIX=()
if [ "$RENDER" = gpu ]; then
  export VGL_DISPLAY=egl
  PREFIX+=(/opt/VirtualGL/bin/vglrun)
fi
echo "[demo] world=$WORLD drones=$DRONES trials=$TRIALS limit=$LIMIT s vis_mode=$VIS_MODE render=$RENDER"

passed=0
for t in $(seq 1 "$TRIALS"); do
  lab="${WORLD}_${DRONES}uav_$t"
  stats="$OUT/$lab"
  mkdir -p "$stats/$DRONES"
  python3 "$HERE/make_headless.py" "$(rospack find murder_swarm)/launch/murder_swarm_$WORLD.launch" \
      "$OUT/$lab.launch" --drones "$DRONES" --stats-dir "$stats" --vis-mode "$VIS_MODE"
  "${PREFIX[@]}" roslaunch "$OUT/$lab.launch" > "$OUT/$lab.log" 2>&1 &
  LAUNCH=$!
  for _ in $(seq 1 30); do rostopic list > /dev/null 2>&1 && break; sleep 1; done
  python3 "$HERE/monitor.py" --drones "$DRONES" --stats-dir "$stats" --limit "$LIMIT" \
      --csv "$OUT/$lab.csv"
  kill -INT "$LAUNCH"
  wait "$LAUNCH" 2> /dev/null
  python3 "$HERE/evaluate.py" --world "$WORLD" --drones "$DRONES" --stats-dir "$stats" --limit "$LIMIT" \
      --csv "$OUT/$lab.csv" --log "$OUT/$lab.log" --label "$lab" --json "$OUT/$lab.json" && passed=$((passed + 1))
  sleep 3
done
kill "$XVFB"
if [ "$passed" -eq "$TRIALS" ]; then echo "[demo] RESULT: PASS ($passed/$TRIALS trials)"; exit 0; fi
echo "[demo] RESULT: FAIL ($passed/$TRIALS trials passed)"
exit 1
