cmake_minimum_required(VERSION 3.0.2)
project(hybrid_astar_cpp)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  nav_msgs
  geometry_msgs
  visualization_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
)
find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp nav_msgs geometry_msgs visualization_msgs std_msgs tf2 tf2_geometry_msgs
  DEPENDS EIGEN3
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

# planner_node: Hybrid A* + smoothing + velocity profile + inverse kinematics
add_executable(planner_node
  src/main.cpp
  src/planner_node.cpp
  src/grid_collision.cpp
  src/curves.cpp
  src/hybrid_astar.cpp
  src/smoother.cpp
  src/curvature.cpp
  src/reference_trajectory.cpp
  src/velocity_profile.cpp
  src/inverse_kinematics.cpp
)
target_link_libraries(planner_node ${catkin_LIBRARIES})

# mpc_node: dynamic-bicycle MPC tracking
add_executable(mpc_node
  src/mpc_main.cpp
  src/mpc_node.cpp
  src/mpc_controller.cpp
)
target_link_libraries(mpc_node ${catkin_LIBRARIES})

install(TARGETS planner_node mpc_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY launch rviz config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(PROGRAMS
  scripts/gui_node.py
  scripts/kinematic_simulator.py
  scripts/path_vehicle_visualizer.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
