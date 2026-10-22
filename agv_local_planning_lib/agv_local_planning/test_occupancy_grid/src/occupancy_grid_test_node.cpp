#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

#include "agv_local_planning/algo/cost_map/occupancy_grid/occupancy_grid.h"

namespace
{

class OccupancyGridTestNode : public rclcpp::Node
{
public:
  OccupancyGridTestNode()
  : Node("occupancy_grid_test_node")
  {
    buildMessage();
    // transient_local QoS 等价于 ROS1 的 latched 发布，晚订阅者也能收到最新一帧地图
    pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/test/occupancy_grid",
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    timer_ = create_wall_timer(std::chrono::seconds(1), [this]() { publishMessage(); });
  }

private:
  void buildMessage()
  {
    using namespace agv_local_planning::cost_map;

    GridConfig cfg;
    cfg.resolution = 0.2;
    cfg.width = 200;
    cfg.height = 200;
    cfg.origin_x = -20.0;
    cfg.origin_y = -20.0;

    OccupancyGrid grid(cfg);

    // 构造一些示例占据点（一个圆盘和一条直线）
    PointCloud pc;
    for (double x = -5.0; x <= 5.0; x += 0.1) {
      for (double y = -5.0; y <= 5.0; y += 0.1) {
        if (std::hypot(x, y) < 4.5) {
          PointXYZ p; p.x = x; p.y = y; p.z = 0.0; pc.push_back(p);
        }
      }
    }
    // 直线障碍
    for (double x = -10.0; x <= 10.0; x += 0.1) {
      PointXYZ p; p.x = x; p.y = 8.0; p.z = 0.0; pc.push_back(p);
    }

    Pose sensor_pose; sensor_pose.x = 0; sensor_pose.y = 0; sensor_pose.yaw = 0;
    grid.update(pc, sensor_pose);

    msg_.header.frame_id = "map";
    msg_.info.resolution = cfg.resolution;
    msg_.info.width = cfg.width;
    msg_.info.height = cfg.height;
    msg_.info.origin.position.x = cfg.origin_x;
    msg_.info.origin.position.y = cfg.origin_y;
    msg_.info.origin.position.z = 0.0;
    msg_.info.origin.orientation.w = 1.0;

    msg_.data.resize(cfg.width * cfg.height);
    for (int iy = 0; iy < cfg.height; ++iy) {
      for (int ix = 0; ix < cfg.width; ++ix) {
        double p = grid.queryCellProbability(ix, iy);
        int idx = iy * cfg.width + ix;
        if (p > 0.65) msg_.data[idx] = 100;
        else if (p < 0.35) msg_.data[idx] = 0;
        else msg_.data[idx] = -1;
      }
    }
  }

  void publishMessage()
  {
    msg_.header.stamp = now();
    pub_->publish(msg_);
  }

  nav_msgs::msg::OccupancyGrid msg_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OccupancyGridTestNode>());
  rclcpp::shutdown();
  return 0;
}
