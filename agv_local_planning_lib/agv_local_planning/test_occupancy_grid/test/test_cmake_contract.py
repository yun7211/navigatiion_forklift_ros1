from pathlib import Path


PACKAGE_DIR = Path(__file__).resolve().parents[1]
CMAKE = (PACKAGE_DIR / "CMakeLists.txt").read_text(encoding="utf-8")
PACKAGE_XML = (PACKAGE_DIR / "package.xml").read_text(encoding="utf-8")
NODE_SRC = (PACKAGE_DIR / "src" / "occupancy_grid_test_node.cpp").read_text(encoding="utf-8")


def test_build_system_is_ament_cmake():
    assert "find_package(ament_cmake REQUIRED)" in CMAKE
    assert "ament_package()" in CMAKE
    assert "catkin" not in CMAKE
    assert "catkin" not in PACKAGE_XML


def test_occupancy_grid_impl_is_compiled_into_executable():
    # ROS1 版本从未编译 occupancy_grid.cpp，节点无法链接；ROS2 版本必须将其编入
    assert "occupancy_grid.cpp" in CMAKE
    assert "add_executable(occupancy_grid_test_node" in CMAKE


def test_no_roscpp_remnants():
    assert "roscpp" not in PACKAGE_XML
    assert "ros/ros.h" not in NODE_SRC
    assert "ros::" not in NODE_SRC


def test_package_xml_is_format_3_with_ros2_deps():
    assert 'format="3"' in PACKAGE_XML
    assert "<buildtool_depend>ament_cmake</buildtool_depend>" in PACKAGE_XML
    assert "<depend>rclcpp</depend>" in PACKAGE_XML
    assert "<depend>nav_msgs</depend>" in PACKAGE_XML
    # sensor_msgs 是 ROS1 遗留依赖，代码中从未使用
    assert "sensor_msgs" not in PACKAGE_XML


def test_ros2_node_uses_transient_local_for_latched_publisher():
    assert "rclcpp" in NODE_SRC
    # transient_local 等价于 ROS1 的 latched 发布
    assert "transient_local" in NODE_SRC


def test_ros2_apis_replace_ros1_apis():
    assert "rclcpp::init" in NODE_SRC
    assert "rclcpp::spin" in NODE_SRC
    assert "create_wall_timer" in NODE_SRC


def test_interface_names_preserved():
    # 迁移要求保留话题 / frame / 可执行名
    assert '"/test/occupancy_grid"' in NODE_SRC
    assert '"map"' in NODE_SRC
    assert "occupancy_grid_test_node" in NODE_SRC
