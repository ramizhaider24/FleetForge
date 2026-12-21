# ROS 2 integration

Packages in `ros2/`: `fleetforge_interfaces` (msgs `RobotState`, `FleetStatus`, `MarkerDetection`; srvs `SubmitOrder`, `CancelOrder`, `SetRobotFault`; action `DeliverOrder`) and `fleetforge_ros` (nodes `sim_bridge`, `marker_detector`, launch `fleet.launch.py`, xacro URDF `fleetbot.urdf.xacro`, `config/params.yaml`).

**Verified** inside the `fleetforge-dev` Docker image (ROS 2 **Humble**, Ubuntu 22.04) by `ros2/scripts/integration_test.sh`: 18/18 checks pass (`results/ros2_integration.txt`):
node list; one `robot_state_publisher` per robot from the URDF; `nav_msgs/Odometry`; `sensor_msgs/LaserScan`; `/fleet/status`; TF chain `map → robot_i/odom → robot_i/base_link` and URDF `base_link → laser_link`; parameter get/set; services accept/reject/cancel/fault-injection; action `deliver_order` completes with feedback; synthetic camera `mono8` image; ArUco detections with station type.

TF follows REP-105 style: `map→odom` is the EKF correction, `odom→base_link` is drifting odometry.
The bridge compiles the same C++ engine sources in-tree; the sim runs at `speed` ticks/s on wall-clock (the engine itself stays wall-clock independent).

**Not done / not verified:** Gazebo (not installed, no physics simulation), RViz (not run; no display), Nav2, multi-machine DDS, real robot hardware. The camera and LiDAR are synthetic generators, not Gazebo sensors.
Run: `./ff ros2` (builds the image if needed; first build is slow).
