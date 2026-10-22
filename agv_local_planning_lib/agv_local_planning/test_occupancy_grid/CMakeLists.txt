cmake_minimum_required(VERSION 3.8)
project(test_occupancy_grid)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)

# 节点复用同级 agv_local_planning 库中的 OccupancyGrid 实现。
# 源码里以 "agv_local_planning/algo/..." 前缀 include，因此需要把库根目录加入 include 路径。
# CMAKE_CURRENT_SOURCE_DIR 为 realpath，符号链接进其他工作空间时相对路径仍然成立。
set(AGV_LIBRARY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(OCCUPANCY_GRID_HEADER "${AGV_LIBRARY_ROOT}/agv_local_planning/algo/cost_map/occupancy_grid/occupancy_grid.h")
if(NOT EXISTS "${OCCUPANCY_GRID_HEADER}")
  message(FATAL_ERROR
    "OccupancyGrid header not found at ${OCCUPANCY_GRID_HEADER}. "
    "Keep this package next to the agv_local_planning directory of the "
    "agv_local_planning_lib repository.")
endif()

# occupancy_grid.cpp 与节点一起编译（ROS1 版本漏编了该实现文件，无法链接）
add_executable(occupancy_grid_test_node
  src/occupancy_grid_test_node.cpp
  ../algo/cost_map/occupancy_grid/occupancy_grid.cpp
)
target_include_directories(occupancy_grid_test_node PRIVATE ${AGV_LIBRARY_ROOT})
ament_target_dependencies(occupancy_grid_test_node rclcpp nav_msgs)

install(TARGETS occupancy_grid_test_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(occupancy_grid_contract_test
    test/test_cmake_contract.py
  )
endif()

ament_package()
