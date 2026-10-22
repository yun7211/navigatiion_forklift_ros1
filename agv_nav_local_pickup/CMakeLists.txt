cmake_minimum_required(VERSION 3.0.2)
project(agv_nav_local_pickup)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  agv_nav_msgs
  nav_msgs
  geometry_msgs
)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

# Vendored library: sibling directory of this package inside the ROS1 workspace.
set(AGV_LIBRARY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../agv_local_planning_lib"
  CACHE PATH "Root of the vendored agv_local_planning_lib sources")
set(POLYNOMIAL_ROOT "${AGV_LIBRARY_ROOT}/agv_local_planning/algo/local_planning")
if(NOT EXISTS "${POLYNOMIAL_ROOT}/QuinticPolynomialPlanner/QuinticPolynomial/quintic_polynomial_planner.cpp" OR
   NOT EXISTS "${POLYNOMIAL_ROOT}/CubicPolynomialPlanner/CubicPolynomial/cubic_polynomial_planner.cpp" OR
   NOT EXISTS "${AGV_LIBRARY_ROOT}/agv_local_planning/common/types/local_planner_io.h")
  message(FATAL_ERROR
    "The pickup-compatible planning library is missing. "
    "Set AGV_LIBRARY_ROOT to the vendored agv_local_planning_lib source directory.")
endif()

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES pickup_planner pickup_planner_node
  CATKIN_DEPENDS roscpp agv_nav_msgs nav_msgs geometry_msgs
  DEPENDS EIGEN3 yaml-cpp
)

include_directories(
  include
  ${AGV_LIBRARY_ROOT}
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

# Polynomial planners are compiled directly into this target (same as the ROS2 package).
add_library(pickup_planner
  src/pickup_planner.cpp
  ${POLYNOMIAL_ROOT}/QuinticPolynomialPlanner/QuinticPolynomial/quintic_polynomial_planner.cpp
  ${POLYNOMIAL_ROOT}/CubicPolynomialPlanner/CubicPolynomial/cubic_polynomial_planner.cpp
)
target_compile_definitions(pickup_planner PUBLIC AGV_LOCAL_PLANNING_USE_STD_LOG)
target_link_libraries(pickup_planner ${catkin_LIBRARIES} yaml-cpp)
add_dependencies(pickup_planner ${catkin_EXPORTED_TARGETS})

add_library(pickup_planner_node src/pickup_planner_node.cpp)
target_link_libraries(pickup_planner_node pickup_planner ${catkin_LIBRARIES})
add_dependencies(pickup_planner_node ${catkin_EXPORTED_TARGETS})

add_executable(get_pickup_path_node src/pickup_planner_main.cpp)
target_link_libraries(get_pickup_path_node pickup_planner_node ${catkin_LIBRARIES})
add_dependencies(get_pickup_path_node ${catkin_EXPORTED_TARGETS})

install(TARGETS pickup_planner pickup_planner_node get_pickup_path_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
