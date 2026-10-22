cmake_minimum_required(VERSION 3.0.2)
project(forklift_description)

find_package(catkin REQUIRED)

catkin_package()

# Install the xacro model, rviz config and meshes. The large mesh set is
# installed as-is so package://forklift_description/meshes/... resolves both
# from the source tree and from an installed workspace.
install(DIRECTORY urdf launch meshes
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
