cmake_minimum_required(VERSION 3.0.2)
project(agv_nav_pallet_detection_yolo)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  agv_nav_msgs
  cv_bridge
  geometry_msgs
  message_filters
  pcl_conversions
  sensor_msgs
  tf2_geometry_msgs
  tf2_ros
)
find_package(OpenCV REQUIRED COMPONENTS core dnn imgproc)
find_package(PCL REQUIRED COMPONENTS common filters io registration search segmentation)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}_core
  CATKIN_DEPENDS roscpp agv_nav_msgs cv_bridge geometry_msgs message_filters pcl_conversions sensor_msgs tf2_geometry_msgs tf2_ros
  DEPENDS OpenCV PCL
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

add_definitions(${PCL_DEFINITIONS})

# ROS-agnostic core (OpenCV ONNX detection + PCL pallet registration).
add_library(${PROJECT_NAME}_core
  src/yolo_detector.cpp
  src/pallet_registration.cpp
)
target_link_libraries(${PROJECT_NAME}_core ${OpenCV_LIBS} ${PCL_LIBRARIES})

add_executable(yolo_pallet_detector_node src/yolo_pallet_detector_node.cpp)
target_link_libraries(yolo_pallet_detector_node
  ${PROJECT_NAME}_core
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)
add_dependencies(yolo_pallet_detector_node ${catkin_EXPORTED_TARGETS})

install(TARGETS ${PROJECT_NAME}_core yolo_pallet_detector_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
