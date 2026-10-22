# occupancy_grid 单元测试（ROS2 节点）

说明：该测试是一个 ROS2 节点，使用本仓库中的 `OccupancyGrid` 实现将合成点云转换为占据栅格，
发布为 `nav_msgs/msg/OccupancyGrid`（话题 `/test/occupancy_grid`，transient-local QoS 等价于
ROS1 的 latched 发布），可在 RViz2 中查看。栅格内包含一个圆形障碍和一条直线障碍。

## 构建

包位于 `agv_local_planning/test_occupancy_grid`，未挂接主库的 CMake，需单独构建。

方式一：在库根目录直接构建（依赖 colcon-recursive-crawl，包含于 colcon-common-extensions）：

```bash
cd agv_local_planning_lib-master
colcon build --base-paths .
source install/setup.bash
```

方式二：符号链接进任意 ROS2 工作空间：

```bash
ln -s <path>/agv_local_planning_lib-master/agv_local_planning/test_occupancy_grid ~/ros2_ws/src/
cd ~/ros2_ws
colcon build --packages-select test_occupancy_grid
source install/setup.bash
```

## 运行

```bash
ros2 run test_occupancy_grid occupancy_grid_test_node
ros2 topic echo /test/occupancy_grid --once   # 应输出 200×200 的栅格
```

在 RViz2 中添加 Map 显示：Topic 选 `/test/occupancy_grid`，Fixed Frame 选 `map`。

## 测试

```bash
colcon test --base-paths . --packages-select test_occupancy_grid
colcon test-result --verbose
```

注意：节点通过相对路径直接复用仓库内 `agv_local_planning/algo/cost_map/occupancy_grid` 的
头文件与实现（该模块无外部依赖），构建时会把 `occupancy_grid.cpp` 一并编译进节点。
