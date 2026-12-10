#!/bin/bash
# Headless CAT-RRT demo: runs the benchmark node on the paper's sphere scenes
# with CAT-RRT (ContactTRRTDuo + FieldAlign) and the baselines (RRT*, BIT*
# with the FieldMagnitude obstacle-overlap cost), then summarises the CSV.
set -o pipefail
source /ws/devel/setup.bash
SCENES=${SCENES:-"3 4"}
CAT_TRIALS=${CAT_TRIALS:-8}
BASE_TRIALS=${BASE_TRIALS:-2}
TIME=${TIME:-60}
PLANNERS_CAT=${PLANNERS_CAT:-"ContactTRRTDuo:FieldAlign"}
PLANNERS_BASE=${PLANNERS_BASE:-"RRTstar:FieldMagnitude,BITstar:FieldMagnitude"}
PORT=${ROS_PORT:-11692}
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:${PORT}}
PORT=$(echo "$ROS_MASTER_URI" | sed 's#.*:##')
mkdir -p /results
CSV=/results/bench.csv
rm -f "$CSV"
roscore -p "$PORT" >/results/roscore.log 2>&1 &
RC=$!
sleep 4
run() { # planners trials scene
  echo "[demo] scene $3: $1 x $2 trials (limit ${TIME}s)"
  roslaunch catrrt_bench bench.launch planners:="$1" trials:="$2" scene:="$3" \
     time:="$TIME" csv:="$CSV" > /results/bench_scene$3_$(echo $1|cut -c1-8).log 2>&1
  grep -a "^\[bench\]" /results/bench_scene$3_$(echo $1|cut -c1-8).log
}
for s in $SCENES; do
  [ "$CAT_TRIALS" -gt 0 ] && run "$PLANNERS_CAT" "$CAT_TRIALS" "$s"
  [ "$BASE_TRIALS" -gt 0 ] && run "$PLANNERS_BASE" "$BASE_TRIALS" "$s"
done
kill $RC; wait $RC 2>/dev/null
python3 /ws/src/catrrt_bench/summarize.py "$CSV"
