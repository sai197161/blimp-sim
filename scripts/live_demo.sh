#!/usr/bin/env bash
# Live demo at the lab machine's own screen: Gazebo GUI with the arena + RViz with the blimp's sensors,
# while the blimp flies laps. Close the RViz window or press Ctrl-C here to stop everything.
#
#   bash scripts/live_demo.sh                    # arena_solo: one blimp, full sensor stack
#   bash scripts/live_demo.sh arena_1v1          # plus an opponent blimp patrolling
#   bash scripts/live_demo.sh arena_solo loop    # another flight pattern (track | loop | figure8 | ...)
#   bash scripts/live_demo.sh arena_solo track ekf   # EKF baseline: RViz shows EKF vs ground truth, the
#                                                    # terminal prints the EKF's error every 5 s
#
# Needs a desktop session (not SSH without X forwarding). For the recorded, headless version: scripts/demo.sh
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SCENARIO="${1:-arena_solo}"
PATTERN="${2:-track}"
MODE="${3:-gt}"      # gt: sensors placed at the true pose | ekf: dead-reckoning EKF baseline vs truth
case "$MODE" in gt|ekf) ;; *) echo "mode must be gt or ekf"; exit 1 ;; esac
AGENT="${AGENT:-blimp}"
GEN="$ROOT/generated/$SCENARIO"
LOG="$ROOT/demo_out/live_$(date +%Y%m%d_%H%M%S)_${SCENARIO}"

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "ROS 2 Humble not found: run this on the lab machine (Ubuntu 22.04 + Humble + Gazebo Fortress)."
  exit 1
fi
if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
  echo "No display found: run this from a terminal on the lab machine's desktop, not over plain SSH."
  echo "(Over SSH, use the recorded version instead: bash scripts/demo.sh)"
  exit 1
fi
set +u; source /opt/ros/humble/setup.bash; set -u   # ROS setup scripts read unset variables
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-45}"
export IGN_PARTITION="${IGN_PARTITION:-blimp_live_$USER}"
export GZ_PARTITION="$IGN_PARTITION"
mkdir -p "$LOG"

PIDS=()
cleanup() {
  echo; echo "== stopping"
  for p in "${PIDS[@]}"; do kill -INT -- "-$p" 2>/dev/null; done
  sleep 3
  for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
  pkill -f "ign gazebo.*$GEN/world.sdf" 2>/dev/null
  true
}
trap cleanup EXIT

echo "== starting $SCENARIO with the Gazebo window (logs in $LOG)"
# gt : the true pose is published as TF blimp/odom -> blimp/base_link, so RViz places the sensors correctly
# ekf: robot_localization publishes that TF from IMU + optical flow + barometer + ToF (it starts at the
#      spawn pose, so blimp/odom = world frame and the two paths can be overlaid)
setsid ros2 launch "$ROOT/launch/scenario.launch.py" scenario:="$SCENARIO" headless:=false \
    odom_source:="$MODE" others:=patrol >"$LOG/sim.log" 2>&1 &
PIDS+=($!)

echo -n "== waiting for the sim"
end=$((SECONDS + 120))
until timeout 3 ros2 topic echo --once "/$AGENT/odom_gt" >/dev/null 2>&1; do
  echo -n "."
  if [ $SECONDS -gt $end ]; then echo; echo "sim did not come up, last lines of $LOG/sim.log:"; tail -20 "$LOG/sim.log"; exit 1; fi
done
echo " up"

# The ground-truth odometry message is stamped in frame <agent>/gt_odom: tie it to <agent>/odom (both = world)
setsid ros2 run tf2_ros static_transform_publisher --frame-id "$AGENT/odom" --child-frame-id "$AGENT/gt_odom" \
    --ros-args -p use_sim_time:=true >"$LOG/gt_frame.log" 2>&1 &
PIDS+=($!)

echo "== flying '$PATTERN' (keeps going until you stop the demo)"
setsid python3 "$ROOT/scripts/waypoint_flight.py" --ros-args -p use_sim_time:=true -p agent:="$AGENT" \
    -p info_file:="$GEN/scenario_info.yaml" -p pattern:="$PATTERN" -p timeout:=3600.0 >"$LOG/flight.log" 2>&1 &
PIDS+=($!)

RVIZ_CFG="$ROOT/config/live_demo.rviz"
if [ "$MODE" = ekf ]; then
  RVIZ_CFG="$ROOT/config/live_demo_ekf.rviz"
  echo "== EKF error vs ground truth, every 5 s:"
  setsid python3 "$ROOT/scripts/ekf_error_monitor.py" --ros-args -p use_sim_time:=true -p agent:="$AGENT" &
  PIDS+=($!)
fi

echo "== opening RViz: close its window (or Ctrl-C here) to stop the demo"
echo "   In Gazebo: right-click the blimp in the scene (or in the Entity Tree) -> Follow, to keep it in view."
setsid rviz2 -d "$RVIZ_CFG" --ros-args -p use_sim_time:=true >"$LOG/rviz.log" 2>&1 &
RVIZ=$!
PIDS+=($RVIZ)
wait $RVIZ
