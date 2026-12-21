cmake_minimum_required(VERSION 3.8)
project(fleetforge_ros)
set(CMAKE_CXX_STANDARD 20)
find_package(ament_cmake REQUIRED)
foreach(p rclcpp rclcpp_action fleetforge_interfaces nav_msgs sensor_msgs geometry_msgs tf2_ros tf2_geometry_msgs std_msgs)
  find_package(${p} REQUIRED)
endforeach()
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)
find_package(Threads REQUIRED)

# The core engine is compiled in-tree from the repository (single source of truth), not copied.
set(FF_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)
add_library(ff_core STATIC ${FF_ROOT}/engine/src/planning.cpp ${FF_ROOT}/engine/src/sim.cpp ${FF_ROOT}/engine/src/localization.cpp ${FF_ROOT}/engine/src/perception.cpp)
target_include_directories(ff_core PUBLIC ${FF_ROOT}/engine/include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(ff_core PUBLIC ${OpenCV_LIBS} Threads::Threads)

add_executable(sim_bridge src/sim_bridge.cpp)
target_link_libraries(sim_bridge ff_core)
ament_target_dependencies(sim_bridge rclcpp rclcpp_action fleetforge_interfaces nav_msgs sensor_msgs geometry_msgs tf2_ros tf2_geometry_msgs std_msgs)

add_executable(marker_detector src/marker_detector.cpp)
target_link_libraries(marker_detector ff_core)
ament_target_dependencies(marker_detector rclcpp fleetforge_interfaces sensor_msgs geometry_msgs std_msgs)

install(TARGETS sim_bridge marker_detector DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch urdf config rviz DESTINATION share/${PROJECT_NAME})
ament_package()
