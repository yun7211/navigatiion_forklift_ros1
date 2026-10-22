#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace agv_nav_local_pickup {

struct Pose {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct Grid {
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  double resolution = 0.0;
  Pose origin;
  std::vector<std::int8_t> data;
};

struct Config {
  double wheelbase = 1.295;
  double max_steering = 1.0;
  double speed = 0.1;
  double insertion_distance = 1.2;
  int direction = -1;  // Forks face -x: insert in reverse without rotating the body.
  double body_front = 0.95;
  double body_rear = 0.95;
  double half_width = 0.55;
  double safety_margin = 0.05;
  double max_acceleration = 0.2;
  double max_jerk = 0.5;
  double max_time = 60.0;
};

struct Point {
  Pose pose;
  double steering = 0.0;
  double speed = 0.0;
};

struct Result {
  bool valid = false;
  std::string error;
  std::vector<Point> path;
};

// Goal is the vehicle reference pose at pickup, not the raw pallet centre.
Result planPickup(const Pose &start, const Pose &goal, const Grid &map,
                  const Config &config);

}  // namespace agv_nav_local_pickup
