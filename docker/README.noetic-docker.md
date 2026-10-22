# Docker environment: Ubuntu 20.04 + ROS Noetic

This Docker setup targets the default Gazebo/RViz simulation entry point of `navigation_agv`.

## Project runtime analysis

The repository is a ROS1 catkin workspace source tree. The default simulation entry point is:

```bash
roslaunch agv_nav_launch single_truck.launch
```

That launch path starts Gazebo, loads the basement map, starts the CitiTruck simulation, launches the navigation/planning/control nodes, and opens RViz.

Required runtime groups:

- ROS Noetic desktop stack: `roscore`, `roslaunch`, RViz, Gazebo integration.
- Gazebo simulation stack: `gazebo_ros_pkgs`, `gazebo_plugins`, `gazebo_msgs`, Gazebo development headers for local plugins.
- Navigation/visualization messages: `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `std_msgs`, `visualization_msgs`.
- Transform and geometry libraries: `tf`, `tf_conversions`, `laser_geometry`, `angles`.
- Point cloud and camera conversion: `pcl_ros`, `pcl_conversions`, `cv_bridge`.
- Utility packages: `map_server`, `resource_retriever`, `urdf`, `xacro`, `rosbag`.
- External optimizer: ACADO Toolkit, built from source and installed into `/usr/local`.

The workspace is migrated to Noetic package conventions (`package.xml format="2"`, `exec_depend`, `python3` scripts, Noetic gazebo dependency keys). Optional external description packages used only by disabled xacro branches, such as `asus_description` and `kinect2_description`, are skipped during the default Docker build.

## Build image

From the repository root:

```bash
docker build -f docker/Dockerfile.noetic -t navigation_agv:noetic .
```

The build performs:

- Ubuntu 20.04 + ROS Noetic base setup.
- Installation of ROS/Gazebo/PCL/TF/map dependencies.
- ACADO source build and install.
- `catkin_make -DCMAKE_BUILD_TYPE=Release`.
- Static validation of `agv_nav_launch single_truck.launch` using `roslaunch --files`.

## Run directly

The image default command starts the main simulation launch:

```bash
docker run --rm -it --network host navigation_agv:noetic
```

For a shell instead:

```bash
docker run --rm -it --network host navigation_agv:noetic bash
```

## Run with GUI on Linux host

Gazebo and RViz require X11 access:

```bash
xhost +local:docker
docker compose -f docker/docker-compose.noetic.yml up --build navigation_agv
```

Open a development shell with the source tree mounted:

```bash
docker compose -f docker/docker-compose.noetic.yml run --rm navigation_agv_shell
```

Inside the shell:

```bash
cd /catkin_ws
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
roslaunch agv_nav_launch single_truck.launch
```

## Notes

- On Windows or macOS hosts, Gazebo/RViz GUI requires an X server or another GUI forwarding setup.
- The container uses `--network host` because ROS1 nodes and Gazebo are simpler to run with host networking.
- The default launch exercised by this image is the simulation launch. The Noetic migration keeps existing ROS names and interfaces unchanged.
