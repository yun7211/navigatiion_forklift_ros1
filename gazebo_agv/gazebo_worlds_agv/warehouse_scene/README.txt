Warehouse 3D Scenes (self-contained)
=====================================

这是从 ros_motion_planning 项目提取出的 5 个 "warehouse" 三维 Gazebo 场景，
包含 world 文件及其引用的全部模型 / 网格 / 贴图，可独立加载。

场景列表
--------
warehouse_scene/
├── warehouse.world                              # 基础仓库（20m x 20m）
├── warehouse_2.world                            # 仓库变体 2（货架/托盘/桶）
├── warehouse_with_obstacles.world               # 仓库 + 锥桶等障碍物
├── warehouse_with_pedestrians.world             # 仓库 + 行人（actor）
├── warehouse_with_obstacles_with_pedestrians.world # 仓库 + 障碍物 + 行人
├── README.txt
└── sim_env/models/                              # 全部 10 个模型（model:// 路径在此解析）
    ├── aws_robomaker_warehouse_Bucket_01
    ├── aws_robomaker_warehouse_ClutteringA_01
    ├── aws_robomaker_warehouse_ClutteringC_01
    ├── aws_robomaker_warehouse_ClutteringD_01
    ├── aws_robomaker_warehouse_PalletJackB_01
    ├── aws_robomaker_warehouse_ShelfD_01
    ├── aws_robomaker_warehouse_ShelfE_01
    ├── construction_cone
    ├── dumpster
    └── shipping_container_conveyor_ariac

使用方式（Linux + Gazebo）
-------------------------
世界里的网格用 model://sim_env/models/... 引用，因此要让 Gazebo 找到模型，
需要把本目录加入 GAZEBO_MODEL_PATH：

    export GAZEBO_MODEL_PATH=$PWD:$GAZEBO_MODEL_PATH

方法一：直接启动 Gazebo（不带 ROS）

    gazebo warehouse.world
    gazebo warehouse_2.world
    gazebo warehouse_with_obstacles.world
    # ... 其余同理

方法二：通过 ROS 启动

    roslaunch gazebo_ros empty_world.launch \
        world_name:=$(pwd)/warehouse.world

注意
----
- 这些 world 文件里没有机器人（turtlebot3 由项目的 launch 文件单独 spawn），
  加载后得到的是纯仓储环境。
- 带 pedestrian 的两个场景里的行人用到了外部插件
  libPedestrianSFMPlugin.so / libPedestrianVisualPlugin.so（来自
  ros_pedestrians_simulation 包），不在本目录内；若未安装，货架/障碍物等
  静态几何仍会正常显示，但行人不会移动。行人动画 walk.dae 为 Gazebo 内置资源。
- 地面和墙使用 Gazebo 内置材质，无需额外文件。
