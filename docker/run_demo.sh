#!/usr/bin/env bash
# Play complete sequences into I2EKF-LO, one after the other, and score the trajectories.
set -eo pipefail
DATA_DIR=${DATA_DIR:-/data}
OUT_DIR=${OUT_DIR:-/out}
RATE=${RATE:-1}
MODE=${MODE:-paper}               # paper | released | wo_i2
SEQUENCES=${SEQUENCES:-corridor}  # corridor parking hall (HIT-TIB), eee_01 ... rtp_03 (NTU VIRAL)
EXTRA=${EXTRA:-}                  # more overrides, e.g. "mapping: {max_iteration: 30}"
HERE=$(cd "$(dirname "$0")" && pwd)
# shellcheck disable=SC1091
source /catkin_ws/devel/setup.bash
ROS_HOME=$(mktemp -d)
export ROS_HOME ROSCONSOLE_STDOUT_LINE_BUFFERED=1
CORE= LAUNCH= RECORD=
trap 'for p in $RECORD $LAUNCH $CORE; do kill "$p" 2>/dev/null || true; done; wait' EXIT

poses() { cat "$1/odometry.txt" 2>/dev/null | wc -l; }

settings() {
  local name=$1
  echo "common: {lid_topic: $TOPIC}"
  if [[ $CONFIG == mid360.yaml && $MODE != released ]]; then echo "initialization: {cut_frame: true}"; fi
  # Eq. 19 of the paper: K is 100. a and b: config/mid360.yaml for the Livox; for the Ouster, which has none in its
  # file, the defaults of laserMapping.cpp (the filter diverges on NTU VIRAL with the values for the Livox).
  if [[ $MODE != released ]]; then echo "adaptive_cov: {use: true, K: 100.0, a: $A, b: $B}"; fi
  # One undistortion per frame: the plain iterated filter, "w/o i2" in the paper.
  if [[ $MODE == wo_i2 ]]; then echo "mapping: {max_undistort: 1}"; fi
  if [[ -n $EXTRA ]]; then echo "$EXTRA"; fi
}

run_sequence() {
  local name=$1 out=$OUT_DIR/$MODE/$1 scans expected last now
  mkdir -p "$out"
  rm -f "${out:?}"/{odometry.txt,scans.txt,node.log}
  case $name in
    eee_*|rtp_*) CONFIG=ouster.yaml TOPIC=/os1_cloud_node1/points INIT=20 CUT=3 A=1.5 B=5.0 ;;
    *) CONFIG=mid360.yaml TOPIC=/livox/lidar INIT=5 CUT=6 A=50.0 B=10.0
       if [[ $MODE == released ]]; then CUT=1; fi ;;
  esac
  settings "$name" > "$out/overrides.yaml"
  scans=$(python3 "$HERE/count_scans.py" "$DATA_DIR/$name.bag" "$TOPIC")
  # The first INIT scans (cut_frame_init_num) are not split, and the first frame only starts the map.
  expected=$((INIT + (scans - INIT) * CUT - 1))
  echo "$scans $expected" > "$out/scans.txt"
  echo "[demo] $MODE $name: $CONFIG, $scans scans, ${RATE}x, load average $(cut -d' ' -f1-3 /proc/loadavg)"
  roslaunch "$HERE/headless.launch" config:="$CONFIG" overrides:="$out/overrides.yaml" > "$out/node.log" 2>&1 &
  LAUNCH=$!
  python3 "$HERE/record_odometry.py" "$out/odometry.txt" &
  RECORD=$!
  until [[ $(timeout 20 rosnode list 2>/dev/null | grep -c -E '^/(i2ekf_lo_mapping|record_odometry)$') == 2 ]]; do
    kill -0 "$LAUNCH" || { cat "$out/node.log"; return 1; }
    sleep 1
  done
  sleep 2
  rosparam dump "$out/parameters.yaml"
  rosbag play --quiet --delay=2 --queue=1000 --rate="$RATE" "$DATA_DIR/$name.bag" --topics "$TOPIC" < /dev/null
  # The node keeps a queue: wait until it sends no more poses.
  last=-1
  now=$(poses "$out")
  while [[ $now != "$last" ]]; do
    sleep 10
    last=$now
    now=$(poses "$out")
  done
  echo "[demo] $MODE $name: finished, load average $(cut -d' ' -f1-3 /proc/loadavg)"
  kill -0 "$LAUNCH" 2>/dev/null || echo "[demo] $name: the node stopped before the end"
  kill "$RECORD" "$LAUNCH" 2>/dev/null || true
  wait "$RECORD" "$LAUNCH" 2>/dev/null || true
  LAUNCH= RECORD=
}

for name in $SEQUENCES; do
  if [[ ! -f $DATA_DIR/$name.bag ]]; then
    echo "[demo] $DATA_DIR/$name.bag is missing: see docker/fetch_data.py"
    echo "[demo] RESULT: FAIL"
    exit 1
  fi
done
roscore > "$ROS_HOME/roscore.log" 2>&1 &
CORE=$!
until rosparam list > /dev/null 2>&1; do sleep 1; done
for name in $SEQUENCES; do
  run_sequence "$name"
done
# shellcheck disable=SC2086
python3 "$HERE/evaluate.py" "$DATA_DIR" "$OUT_DIR" "$MODE" $SEQUENCES | tee "$OUT_DIR/$MODE/result.txt"
grep -q "RESULT: PASS" "$OUT_DIR/$MODE/result.txt"
