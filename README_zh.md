# navigation_agv 项目中文说明

navigation_agv 是一套基于 ROS 的导航与车辆执行软件栈，主要面向叉车、AGV 以及托盘搬运场景。项目最初由奥雷布鲁大学的 NAVIGATION_ORU 相关工作演化而来，覆盖了路径规划、路径平滑、轨迹生成、车辆执行、托盘检测、RViz 可视化以及 Gazebo 仿真等能力。

这份文档用于给中文使用者快速理解整个仓库的定位、模块划分、典型运行方式，以及在使用时需要特别注意的工程约定。

## 项目定位

这个仓库不是单一功能包，而是一整套面向移动机器人/叉车的导航系统集合。它把“任务目标”一路转换成“可执行轨迹”，再交给控制器和执行层落到真实机器人或仿真环境中。

从功能链路上看，项目通常会经历下面几个阶段：

1. 任务输入：给车辆一个目标位姿、目标路径或任务指令。
2. 路径规划：生成离散栅格上的可行运动路径。
3. 路径平滑：优化路径，使转向和驱动更自然。
4. 轨迹生成：结合速度、加速度等约束生成速度曲线。
5. 轨迹执行：通过 MPC 或执行节点将轨迹送给车辆控制器。
6. 视觉/模型辅助：在托盘抓取等场景中，使用 SDF 模型估计托盘姿态。

## 适用场景

仓库中的示例和组件主要覆盖以下几类场景：

- 单车导航与避障
- 多车示例与任务触发
- 托盘半已知位姿下的取放任务
- 仿真环境中的叉车运动控制
- 通过托盘模型进行姿态估计和对齐

如果你的目标是理解“项目整体做什么”，可以先看根目录的 [README.md](README.md)。如果你的目标是排查托盘相关功能，可以重点看 [agv_nav_pallet_detection_sdf/README.md](agv_nav_pallet_detection_sdf/README.md)；如果你在验证碰撞约束提取，可以看 [agv_nav_constraint_extract/README.md](agv_nav_constraint_extract/README.md)。

## 环境与安装

当前仓库说明里给出的推荐环境是 Ubuntu 20.04 LTS + ROS Noetic。

### 推荐方式：Docker

项目提供了 Noetic 的 Docker 方案，适合快速启动和避免系统依赖冲突。入口文档在 [docker/README.noetic-docker.md](docker/README.noetic-docker.md)。

典型流程如下：

```bash
docker build -f docker/Dockerfile.noetic -t navigation_agv:noetic .
docker run --rm -it --network host navigation_agv:noetic
```

### 原生方式

如果你打算直接在宿主机上编译和运行，需要至少安装：

- ROS Noetic desktop-full
- ros-noetic-map-server
- ACADO Toolkit（用于 agv_nav_path_smoother）

仓库原始 README 中建议把源码放到 catkin 工作空间后再编译，默认使用 `catkin_make`，如果要提升某些包的性能，可以切换到 Release 构建。

## 典型运行流程

### 1. 单车示例

单车示例使用：

```bash
roslaunch agv_nav_launch single_truck.launch
```

启动后会打开 Gazebo 和 RViz。用户可以在 RViz 工具栏中选择 “2D Nav Goal” 并点击地图上的目标位置，系统会自动完成：

- lattice motion planning
- path smoothing
- MPC 轨迹跟踪

### 2. 多车示例

多车示例使用：

```bash
roslaunch agv_nav_launch multiple_trucks.launch
```

这个场景会在空环境里启动三辆车，适合验证多目标任务触发和基础调度逻辑。每辆车都可以通过 RViz 的对应目标按钮设置导航目标。

### 3. 托盘抓取示例

托盘抓取示例使用：

```bash
roslaunch agv_nav_launch click_n_pick.launch
rosservice call /robot1/next_task
```

这个示例演示了一个半已知托盘位姿下的取放流程：先将近似抓取位姿和放置位姿加载到系统中，再通过服务触发任务切换。该场景依赖托盘姿态估计模块和仿真环境中的托盘模型对齐。

## 仓库模块说明

下面按功能对主要包进行归类说明，帮助你快速理解每个模块的职责。

### 基础与通用层

- [agv_nav_generic](agv_nav_generic)：通用类型、接口、序列化与基础工具。
- [agv_nav_geometry](agv_nav_geometry)：二维几何算法，主要用于多边形相交、车辆外形与占用区域计算。
- [agv_nav_conversions](agv_nav_conversions)：通用消息与类型之间的转换工具。
- [agv_nav_msgs](agv_nav_msgs)：项目自定义消息与服务定义。
- [agv_nav_params](agv_nav_params)：系统参数配置集合。
- [agv_nav_node_utils](agv_nav_node_utils)：编写节点时常用的通用辅助工具。

### 规划与轨迹层

- [agv_nav_motion_planner](agv_nav_motion_planner)：基于 lattice 的运动规划器，用于在离散姿态之间快速求解可行运动。
- [agv_nav_constraint_extract](agv_nav_constraint_extract)：根据栅格地图、车辆几何和车辆位姿，提取无碰撞区域和航向范围，是路径平滑的重要前置步骤。
- [agv_nav_path_smoother](agv_nav_path_smoother)：对已有路径进行平滑，减少不必要的转向和行驶操作。
- [agv_nav_trajectory_processor](agv_nav_trajectory_processor)：根据路径以及速度、加速度等约束生成速度曲线。
- [agv_nav_path_pool](agv_nav_path_pool)：基于预定义路径集进行路径规划。

### 控制与执行层

- [agv_nav_mpc](agv_nav_mpc)：基于模型预测控制的跟踪控制器，负责轨迹跟踪与约束处理。
- [agv_nav_vehicle_execution](agv_nav_vehicle_execution)：车辆执行接口，连接协调器和控制器，负责把任务转换成可执行动作。
- [agv_nav_fork_control](agv_nav_fork_control)：叉车操作接口，适用于仿真中的卡车和真实 CitiTruck 平台。
- [agv_nav_coordinator_fake](agv_nav_coordinator_fake)：假协调器，实现与真实协调器相同的接口，但不做实际协调，适合测试。

### 视觉与托盘

- [agv_nav_pallet_detection_sdf](agv_nav_pallet_detection_sdf)：使用 signed distance function 进行欧标托盘姿态估计。
- [agv_nav_rviz](agv_nav_rviz)：将项目中的通用类型显示到 RViz。

### 仿真与工具

- [gazebo_agv](gazebo_agv)：Gazebo 插件、车辆模型、世界文件等资源集合。
- [agv_nav_launch](agv_nav_launch)：示例启动文件集合。
- [agv_nav_rosbag_tools](agv_nav_rosbag_tools)：rosbag 处理工具，例如里程计相关工具。
- [agv_nav_debug](agv_nav_debug)：调试工具集合。

## 数据与调用链理解

如果你想理解一次任务从发起到执行的路径，可以把系统想成下面这条链路：

任务输入 -> 执行节点 -> 规划器 -> 路径平滑器 -> 轨迹处理器 -> MPC 控制器 -> 车辆或仿真。

在托盘抓取场景中，还会多出一条感知辅助链路：

托盘检测服务 -> 托盘姿态估计 -> 任务更新 -> 车辆执行。

## 使用时的注意事项

### 1. TF 帧命名

仓库里有一个明确的约定：tf2 调用时，frame id 不要带前导斜杠。例如，应该使用 `world`，而不是 `/world`。这是这套代码里一个已知的坑，尤其在车辆执行节点里要注意。

### 2. 托盘服务命名空间

托盘姿态估计服务在不同节点命名空间下运行时，服务名会受 robot 前缀影响。项目里常见的模式是通过 robot id 自动拼接成 `/robot1/pallet_estimation_service` 这样的名字。若你在调试服务调用失败，先检查节点命名空间和 robot id 是否一致。

### 3. 构建模式

默认构建模式是 Debug，但像约束提取这类模块在 Release 下会快很多。若你在做性能测试或大规模仿真，建议切换到 Release。

### 4. 托盘示例的成熟度

根目录 README 已说明，click_n_pick 这一类示例属于较老的代码，当前状态并不算特别健壮。它适合做流程理解和集成验证，不建议把它当作稳定生产链路。

## 建议的阅读顺序

如果你第一次接触这个仓库，建议按下面顺序阅读：

1. 先看 [README.md](README.md)，理解整体架构和示例。
2. 再看 [agv_nav_launch](agv_nav_launch) 与 [gazebo_agv](gazebo_agv)，理解仿真如何启动。
3. 接着看 [agv_nav_motion_planner](agv_nav_motion_planner)、[agv_nav_path_smoother](agv_nav_path_smoother)、[agv_nav_mpc](agv_nav_mpc)，理解导航主链路。
4. 如果关注托盘场景，再看 [agv_nav_pallet_detection_sdf](agv_nav_pallet_detection_sdf) 和 [agv_nav_vehicle_execution](agv_nav_vehicle_execution)。
5. 需要排查碰撞或 footprint 问题时，再看 [agv_nav_constraint_extract](agv_nav_constraint_extract) 和 [agv_nav_geometry](agv_nav_geometry)。

## 推荐引用

如果你要在报告、论文或文档中引用这套导航栈，仓库原始 README 推荐的主要参考文献是：

H. Andreasson, J. Saarinen, M. Cirillo, T. Stoyanov, A. Lilienthal, Fast, continuous state path smoothing to improve navigation accuracy, ICRA 2015。

## 补充说明

这个中文文档的目标是帮你快速建立全局认知。真正动手调试时，还是建议回到各个子包的 README、launch 文件和具体节点源码，因为很多服务名、命名空间和参数都在这些地方最终确定。