#!/usr/bin/env bash
# Headless PACS replication demo (CPU only). Prints "[demo] RESULT: PASS|FAIL".
#  1. sara-shield-pacs GTest suite (ctest)
#  2. path-consistency check of the shield library (nominal / PACS / non-PC)
#  3. closed-loop ROS 2 check of safety_shield_node with a dummy human
# ROS setup scripts reference unset variables, so no "set -u" here
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
source /opt/ros2_ws/install/setup.bash
OUT="${DEMO_OUTPUT_DIR:-$(mktemp -d)}"
mkdir -p "$OUT"
CFG="$(ros2 pkg prefix safety_shield_node)/share/safety_shield_node/config"
status=0

echo "[demo] 1/3 sara-shield-pacs unit tests"
ctest --test-dir /opt/src/sara-shield/safety_shield/build --output-on-failure -j3 > "$OUT/ctest.log" 2>&1
ctest_rc=$?
grep -E "tests passed|tests failed|\*\*\*Failed|Not Run" "$OUT/ctest.log"
[ "$ctest_rc" -eq 0 ] && echo "[demo] ctest: PASS" || { echo "[demo] ctest: FAIL"; status=1; }

echo "[demo] 2/3 path-consistency check of the shield library"
/opt/demo/bin/pacs_path_consistency_demo "$CFG" "$OUT" || status=1

echo "[demo] 3/3 closed-loop ROS 2 check (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0})"
ros2 run safety_shield_node safety_shield_node --ros-args \
    --params-file "$CFG/safety_shield_params_panda.yaml" \
    -p robot_name:=panda -p sync_robot_position:=false \
    -p trajectory_config:="$CFG/trajectory_parameters_panda.yaml" \
    -p robot_config:="$CFG/robot_parameters_panda.yaml" \
    -p mocap_config:="$CFG/human_reach_TUM_lab.yaml" > "$OUT/safety_shield_node.log" 2>&1 &
node_pid=$!
python3 /opt/demo/ros_closed_loop_check.py || status=1
kill "$node_pid" 2>/dev/null
wait "$node_pid" 2>/dev/null
echo "[demo] outputs (CSV trajectories, logs) in $OUT"
if [ "$status" -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit "$status"
