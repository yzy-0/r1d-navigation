cmake_minimum_required(VERSION 3.0.2)
project(r1d_bridge)

set(SDK_ROOT "$ENV{HOME}/unitree_sdk2-main")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  nav_msgs
  tf
  sensor_msgs
  std_msgs
  pcl_conversions
)

find_package(PCL REQUIRED)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${SDK_ROOT}/include
  ${SDK_ROOT}/thirdparty/include
  ${SDK_ROOT}/thirdparty/include/ddscxx
)

link_directories(
  ${SDK_ROOT}/lib/aarch64
  ${SDK_ROOT}/thirdparty/lib/aarch64
  ${PCL_LIBRARY_DIRS}
)

add_executable(r1d_bridge src/r1d_bridge.cpp)

target_link_libraries(r1d_bridge
  ${catkin_LIBRARIES}
  unitree_sdk2
  ddsc
  ddscxx
  pthread
  dl
)

add_executable(cloud_ground_filter src/cloud_ground_filter.cpp)

target_link_libraries(cloud_ground_filter
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

set_target_properties(r1d_bridge PROPERTIES
  BUILD_WITH_INSTALL_RPATH TRUE
  INSTALL_RPATH "${SDK_ROOT}/thirdparty/lib/aarch64;${SDK_ROOT}/lib/aarch64"
)
add_executable(grid_cloud_fix src/grid_cloud_fix.cpp)
target_link_libraries(grid_cloud_fix ${catkin_LIBRARIES} ${PCL_LIBRARIES})

add_executable(dense_world_cloud src/dense_world_cloud.cpp)
target_link_libraries(dense_world_cloud ${catkin_LIBRARIES} ${PCL_LIBRARIES})

add_executable(lio_leveler src/lio_leveler.cpp)
target_link_libraries(lio_leveler ${catkin_LIBRARIES} ${PCL_LIBRARIES})

add_executable(cloud_to_scan src/cloud_to_scan.cpp)
target_link_libraries(cloud_to_scan ${catkin_LIBRARIES} ${PCL_LIBRARIES})
