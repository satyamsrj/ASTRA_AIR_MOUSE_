cmake_minimum_required(VERSION 3.0.2)
project(nidar_livox_sim)
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(catkin REQUIRED COMPONENTS roscpp roslib sensor_msgs livox_ros_driver2 gazebo_ros)
find_package(gazebo REQUIRED)
find_package(Eigen3 REQUIRED)

# rotor_vibration.h is shared with PX4's SITL IMU plugin (one vibration model for both IMUs).
if(DEFINED ENV{PX4_SIM_VERSION})
  set(PX4_SIM_VERSION $ENV{PX4_SIM_VERSION})
else()
  set(PX4_SIM_VERSION 1.16.2)
endif()
set(PX4_SITL_GAZEBO_INCLUDE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../simulation/PX4-Autopilot-v${PX4_SIM_VERSION}/Tools/simulation/gazebo-classic/sitl_gazebo-classic/include)
# The header is the same on both trees; a fresh clone without the 1.16.2 tree uses the committed 1.14.3 copy.
if(NOT EXISTS ${PX4_SITL_GAZEBO_INCLUDE}/rotor_vibration.h)
  set(PX4_SITL_GAZEBO_INCLUDE
      ${CMAKE_CURRENT_SOURCE_DIR}/../../../simulation/PX4-Autopilot-v1.14.3/Tools/simulation/gazebo-classic/sitl_gazebo-classic/include)
endif()
if(NOT EXISTS ${PX4_SITL_GAZEBO_INCLUDE}/rotor_vibration.h)
  message(FATAL_ERROR "rotor_vibration.h not found under ${PX4_SITL_GAZEBO_INCLUDE}")
endif()

catkin_package(CATKIN_DEPENDS roscpp sensor_msgs livox_ros_driver2)

include_directories(include ${catkin_INCLUDE_DIRS} ${GAZEBO_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR})
link_directories(${GAZEBO_LIBRARY_DIRS})
list(APPEND CMAKE_CXX_FLAGS "${GAZEBO_CXX_FLAGS}")

add_library(nidar_mid360_points SHARED src/mid360_points_plugin.cpp src/livox_ode_multiray_shape.cpp)
target_link_libraries(nidar_mid360_points ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES} RayPlugin)
add_dependencies(nidar_mid360_points ${catkin_EXPORTED_TARGETS})

# Spinning multi-ring LiDAR (RoboSense Airy 96, Hesai JT128 vehicles): PointCloud2 XYZIRT with
# absolute per-point time, as their ROS 1 drivers publish it.
add_library(nidar_spin_lidar_points SHARED src/spin_lidar_points_plugin.cpp src/livox_ode_multiray_shape.cpp)
target_link_libraries(nidar_spin_lidar_points ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES} RayPlugin)
add_dependencies(nidar_spin_lidar_points ${catkin_EXPORTED_TARGETS})

add_library(nidar_mid360_imu SHARED src/mid360_imu_plugin.cpp)
target_include_directories(nidar_mid360_imu PRIVATE ${PX4_SITL_GAZEBO_INCLUDE})
target_link_libraries(nidar_mid360_imu ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

install(TARGETS nidar_mid360_points nidar_spin_lidar_points nidar_mid360_imu LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
install(DIRECTORY scan_mode DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
