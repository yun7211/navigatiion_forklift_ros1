# 叉车局部规划与轨迹跟踪（ROS2）

项目仅通过 ROS2 / colcon 构建，包含两段式轨迹规划、叉取对准状态机、倒退重试和 C++ MPC 跟踪控制。

## 目录

```text
agv_local_planning/           # 与 ROS 解耦的核心 C++ 代码
├── algo/                    # 多项式、Hybrid A*、占据栅格
├── app/                     # 叉取状态机与应用层规划器
├── common/                  # 数据类型、错误码
└── tools/                   # 日志
ros2/
├── forklift_local_planning/ # 规划、控制、仿真节点及其消息、配置、测试
└── occupancy_grid/          # 占据栅格演示与测试，ROS 包名 test_occupancy_grid
docs/                       # 叉取说明、论文 LaTeX 和 PDF
```

核心目录没有独立构建入口，其源码由 ROS2 包编译。两种 Hybrid A* 实现分别位于 `hybrid_astar_planner/` 和 `hybrid_a_star/`，均予以保留。

## 构建与运行

需要 ROS2 Humble、colcon、Eigen3、yaml-cpp，以及包含 IPOPT 插件的 CasADi C++ 开发库。默认日志使用内部 `jian` 库；没有该库时可启用已有的标准流日志模式。

在仓库根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2 --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DAGV_LOCAL_PLANNING_USE_STD_LOG=ON \
  -Dcasadi_DIR=/opt/casadi/lib/cmake/casadi
source install/setup.bash
ros2 launch forklift_local_planning sim.launch.py
```

`casadi_DIR` 应替换为实际安装目录。使用 `jian` 日志时省略标准流日志选项，并提供该库的头文件与运行环境。

仅构建占据栅格包时不需要 CasADi：

```bash
colcon build --base-paths ros2 --packages-select test_occupancy_grid
```

## 测试与说明

```bash
colcon test --packages-select forklift_local_planning test_occupancy_grid
colcon test-result --verbose
```

- [叉取与控制说明](docs/叉取.md)
- [规划、控制与仿真包](ros2/forklift_local_planning/README.md)
- [占据栅格包](ros2/occupancy_grid/README.md)

叉取规划层不执行碰撞检测，MPC 控制层已移除 CBF 与障碍处理。完整插入深度确认、举升执行与载荷反馈仍需补齐。
