#!/usr/bin/env bash
# Runs INSIDE the fleetforge-dev container: builds both ROS 2 packages, launches the bridge headless, exercises topics/TF/services/actions/params.
set +u
source /opt/ros/humble/setup.bash
cd /work
colcon build --base-paths ros2 --build-base ${BUILD_DIR:-/tmp}/cb --install-base ${BUILD_DIR:-/tmp}/ci --cmake-args -DCMAKE_BUILD_TYPE=Release --event-handlers console_direct+ 2>&1 | grep -iE 'error|fail|CMake Error' -A4 | head -40; [ -f ${BUILD_DIR:-/tmp}/ci/setup.bash ] || { echo BUILD FAILED; exit 2; }
source ${BUILD_DIR:-/tmp}/ci/setup.bash
ros2 launch fleetforge_ros fleet.launch.py robots:=3 speed:=20.0 seed:=1 order_rate:=0.0 > /tmp/launch.log 2>&1 &
LP=$!
sleep 10
ros2 topic list > /dev/null 2>&1; sleep 2
PASS=0; FAIL=0; REPORT=""
check() {  # name, pattern, command...
  local name="$1" pat="$2"; shift 2
  local out ok=0 try
  for try in 1 2 3 4 5; do  # DDS discovery can lag on slow CI runners: retry before failing
    out=$("$@" 2>&1); if echo "$out" | grep -qE "$pat"; then ok=1; break; fi; sleep 3
  done
  if [ $ok = 1 ]; then PASS=$((PASS+1)); REPORT+="PASS  $name"$'\n'; else FAIL=$((FAIL+1)); REPORT+="FAIL  $name"$'\n'"      output: $(echo "$out" | head -5 | tr '\n' ' ')"$'\n'; fi
}
check "node list has sim_bridge and marker_detector" "sim_bridge" bash -c "ros2 node list | grep -E 'sim_bridge|marker_detector' | sort | tr '\n' ' ' | grep marker_detector"
check "robot state publisher nodes (URDF) running" "rsp_2" bash -c "ros2 node list | grep rsp"
check "odometry topic publishes" "frame_id: robot_0/odom" timeout 20 ros2 topic echo --once /robot_0/odom nav_msgs/msg/Odometry
check "LaserScan topic publishes with ranges" "ranges:" timeout 20 ros2 topic echo --once /robot_0/scan sensor_msgs/msg/LaserScan
check "fleet status topic publishes" "orders_released" timeout 20 ros2 topic echo --once /fleet/status fleetforge_interfaces/msg/FleetStatus
check "TF map->robot_0/base_link resolves (map->odom->base_link chain)" "Translation" timeout 15 ros2 run tf2_ros tf2_echo map robot_0/base_link
check "TF from URDF: robot_0/base_link->laser_link" "Translation" timeout 15 ros2 run tf2_ros tf2_echo robot_0/base_link robot_0/laser_link
check "parameter get robots" "Integer value is: 3" ros2 param get /sim_bridge robots
check "parameter set speed" "Set parameter successful" ros2 param set /sim_bridge speed 20.0
check "service submit_order accepts valid order" "accepted=True" ros2 service call /fleet/submit_order fleetforge_interfaces/srv/SubmitOrder "{pickup_x: 0, pickup_y: 1, dropoff_x: 39, dropoff_y: 1, priority: 2}"
check "service submit_order rejects rack cell" "accepted=False" ros2 service call /fleet/submit_order fleetforge_interfaces/srv/SubmitOrder "{pickup_x: 5, pickup_y: 5, dropoff_x: 39, dropoff_y: 1, priority: 0}"
check "service cancel_order unknown id" "cancelled=False" ros2 service call /fleet/cancel_order fleetforge_interfaces/srv/CancelOrder "{order_id: 9999}"
check "action deliver_order completes (with feedback)" "success: true" timeout 150 ros2 action send_goal /fleet/deliver_order fleetforge_interfaces/action/DeliverOrder "{pickup_x: 0, pickup_y: 4, dropoff_x: 39, dropoff_y: 4, priority: 1}" --feedback
check "service set_robot_fault breakdown" "ok=True" ros2 service call /fleet/set_robot_fault fleetforge_interfaces/srv/SetRobotFault "{robot_id: 1, fail: true}"
check "status reflects dead robot" "mode: dead" timeout 20 ros2 topic echo --once /fleet/status fleetforge_interfaces/msg/FleetStatus
check "service set_robot_fault repair" "ok=True" ros2 service call /fleet/set_robot_fault fleetforge_interfaces/srv/SetRobotFault "{robot_id: 1, fail: false}"
check "camera image topic publishes" "encoding: mono8" timeout 20 ros2 topic echo --once /robot_0/camera/image_raw --no-arr
check "ArUco detection published with station type" "station_type: (pickup|dropoff|dock)" timeout 30 ros2 topic echo --once /fleet/markers
kill $LP 2>/dev/null; sleep 2
[ "$FAIL" -ne 0 ] && { echo "--- launch log tail ---"; tail -25 /tmp/launch.log; }
echo "$REPORT"; echo "PASS=$PASS FAIL=$FAIL"
mkdir -p /work/results; { echo "ROS 2 Humble integration test ($(date -u +%FT%TZ))"; [ "$FAIL" -ne 0 ] && { echo "--- launch log tail ---"; tail -25 /tmp/launch.log; }
echo "$REPORT"; echo "PASS=$PASS FAIL=$FAIL"; } > /work/results/ros2_integration.txt
[ "$FAIL" -eq 0 ]
