cmake_minimum_required(VERSION 2.8.3)
project(agv_nav_node_utils)

find_package(catkin REQUIRED COMPONENTS
  cmake_modules
  roscpp
  agv_nav_msgs
  agv_nav_generic
  agv_nav_rviz
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp agv_nav_msgs agv_nav_generic agv_nav_rviz
)

###########
## Build ##
###########

include_directories(
  include 
  ${catkin_INCLUDE_DIRS}
)

add_executable(robot_target_handler_test test/robot_target_handler_test.cpp)
add_dependencies(robot_target_handler_test ${catkin_EXPORTED_TARGETS})
target_link_libraries(robot_target_handler_test
  ${catkin_LIBRARIES}
)

#############
## Install ##
#############

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
