cmake_minimum_required(VERSION 3.0.2)
project(mpc_cbf)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  nav_msgs
  geometry_msgs
  std_msgs
  message_generation
)
# CasADi is required for the MPC-CBF solver; it is optional so the package still
# configures (without building the controller) when CasADi is absent.
find_package(casadi CONFIG QUIET)

add_message_files(
  FILES
  TrajectoryPoint.msg
  LocalTrajectory.msg
  TrajectoryState.msg
  VehicleCmd.msg
)
generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES mpc_cbf_tracking mpc_cbf_controller
  CATKIN_DEPENDS roscpp nav_msgs geometry_msgs std_msgs message_runtime
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

if(casadi_FOUND)
  add_library(mpc_cbf_tracking STATIC src/mpc_cbf_tracking.cpp)
  target_include_directories(mpc_cbf_tracking PUBLIC include)
  target_link_libraries(mpc_cbf_tracking PRIVATE casadi::casadi)

  add_library(mpc_cbf_controller STATIC src/mpc_cbf_controller_node.cpp)
  target_link_libraries(mpc_cbf_controller mpc_cbf_tracking ${catkin_LIBRARIES})
  add_dependencies(mpc_cbf_controller
    ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_generate_messages_cpp)

  add_executable(mpc_cbf_controller_node src/mpc_cbf_controller_main.cpp)
  target_link_libraries(mpc_cbf_controller_node mpc_cbf_controller)
else()
  message(WARNING "casadi not found; skipping the MPC-CBF controller")
endif()

if(casadi_FOUND)
  install(TARGETS mpc_cbf_controller_node
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
endif()
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
