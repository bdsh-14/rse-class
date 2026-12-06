#!/usr/bin/env bash
# Capture evidence for one SearchForTag run.
#
#   ./capture_run.sh found      found_route.yaml
#   ./capture_run.sh exhausted  exhausted_route.yaml
#
# Prerequisites (each in its own terminal, after `source install/setup.bash`):
#   ros2 launch a4_search office.launch.py
#   ros2 launch rse_perception perception.launch.py      (or: ros2 run rse_perception apriltag_pose_adapter --ros-args -p use_sim_time:=true)
#   ros2 launch a4_search search.launch.py
#
# Output: submission/evidence/<name>/
#   route.yaml        the route that was sent
#   goal.txt          `ros2 action send_goal --feedback` output (feedback + result)
#   tag_pose.txt      `ros2 topic echo /a4/tag_pose`, started BEFORE the goal
#   timeline.txt      coordinator log + Nav2 child goal status + /cmd_vel + tag pose, sim time
#   action_info.txt   `ros2 action info` for /search_for_tag and /navigate_to_pose
set -u
NAME=${1:?run name, e.g. found}
ROUTE=${2:?route file, e.g. found_route.yaml}
HERE=$(cd "$(dirname "$0")" && pwd)
OUT="$HERE/evidence/$NAME"
mkdir -p "$OUT"

ROUTE_PATH="$ROUTE"
[ -f "$ROUTE_PATH" ] || ROUTE_PATH="$(ros2 pkg prefix a4_search)/share/a4_search/config/$ROUTE"
cp "$ROUTE_PATH" "$OUT/route.yaml"

echo "== Resetting robot to the start pad (-8.4, 0, yaw 0) with a plain Nav2 goal"
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: -8.4, y: 0.0}, orientation: {w: 1.0}}}}" \
  | tail -1
sleep 2

{
  echo '$ ros2 action info /search_for_tag'; ros2 action info /search_for_tag
  echo; echo '$ ros2 action info /navigate_to_pose'; ros2 action info /navigate_to_pose
} > "$OUT/action_info.txt" 2>&1

echo "== Starting recorders"
ros2 topic echo /a4/tag_pose > "$OUT/tag_pose.txt" 2>&1 &
ECHO_PID=$!
python3 "$HERE/timeline_recorder.py" "$OUT/timeline.txt" &
REC_PID=$!
sleep 3   # let subscriptions match before the goal goes out

GOAL=$(ros2 run a4_search route_goal "$ROUTE_PATH")
echo "== Sending SearchForTag goal"
{
  echo "\$ ros2 action send_goal --feedback /search_for_tag a4_interfaces/action/SearchForTag \"$GOAL\""
  ros2 action send_goal --feedback /search_for_tag a4_interfaces/action/SearchForTag "$GOAL"
} 2>&1 | tee "$OUT/goal.txt"

sleep 3   # catch the trailing zero command / child goal status
kill -INT $ECHO_PID $REC_PID 2>/dev/null
wait $ECHO_PID $REC_PID 2>/dev/null
echo "== Evidence written to $OUT"
