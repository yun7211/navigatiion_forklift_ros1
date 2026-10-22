cmake_minimum_required(VERSION 2.8.3)
project(agv_nav_debug)

find_package(catkin REQUIRED COMPONENTS
  cmake_modules
  roscpp
  agv_nav_msgs
  agv_nav_generic
  agv_nav_rviz
  agv_nav_conversions
  agv_nav_geometry
  agv_nav_node_utils
  tf
)

find_package(Boost REQUIRED COMPONENTS system thread program_options)

find_package(Eigen3)
if(NOT EIGEN3_FOUND)
  # Fallback to cmake_modules
  find_package(cmake_modules REQUIRED)
  find_package(Eigen REQUIRED)
  set(EIGEN3_INCLUDE_DIRS ${EIGEN_INCLUDE_DIRS})
else()
  set(EIGEN3_INCLUDE_DIRS ${EIGEN3_INCLUDE_DIR})
endif()


catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp agv_nav_msgs agv_nav_generic agv_nav_rviz agv_nav_conversions agv_nav_geometry agv_nav_node_utils tf agv_nav_rviz agv_nav_conversions agv_nav_geometry
  DEPENDS Boost
)

###########
## Build ##
###########

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(control_log_parser src/control_log_parser_main.cpp)
add_dependencies(control_log_parser ${catkin_EXPORTED_TARGETS})
target_link_libraries(control_log_parser
  ${catkin_LIBRARIES}
  ${Boost_LIBRARIES}
)

#############
## Install ##
#############

install(TARGETS control_log_parser
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
       )
