#!/usr/bin/env bash
# Visual smoke test: launch the fleet, open RViz2 under Xvfb (software GL), capture one screenshot. Run inside fleetforge-dev:
#   docker run --rm -v "$PWD":/work -v ffbuild:/ros_build fleetforge-dev bash /work/ros2/scripts/rviz_headless.sh
set +u; source /opt/ros/humble/setup.bash
BUILD=${BUILD_DIR:-/ros_build}
[ -f $BUILD/ci/setup.bash ] || colcon build --base-paths /work/ros2 --build-base $BUILD/cb --install-base $BUILD/ci --cmake-args -DCMAKE_BUILD_TYPE=Release >/dev/null
source $BUILD/ci/setup.bash
ros2 launch fleetforge_ros fleet.launch.py robots:=3 speed:=20.0 seed:=1 order_rate:=0.05 > /tmp/launch.log 2>&1 &
sleep 8; export LIBGL_ALWAYS_SOFTWARE=1
xvfb-run -a -s "-screen 0 1100x700x24" bash -c 'rviz2 -d /work/ros2/fleetforge_ros/rviz/fleet.rviz > /tmp/rviz.log 2>&1 & sleep 25; import -window root /work/docs/screenshots/rviz-headless.png; kill %1'
echo "screenshot: /work/docs/screenshots/rviz-headless.png"
