#include "agv_nav_local_pickup/pickup_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "agv_local_planning/algo/local_planning/QuinticPolynomialPlanner/QuinticPolynomial/quintic_polynomial_planner.h"
#include "agv_local_planning/algo/local_planning/CubicPolynomialPlanner/CubicPolynomial/cubic_polynomial_planner.h"

namespace agv_nav_local_pickup {
namespace {
constexpr double kPi = 3.14159265358979323846;
using NativePoint = agv::local_planning::common::PosePoint;

double angle(double value) { return std::atan2(std::sin(value), std::cos(value)); }
bool finite(const Pose &pose) {
  return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
}

NativePoint nativePoint(const Pose &pose, double speed, int direction) {
  NativePoint point{};
  point.x = pose.x;
  point.y = pose.y;
  point.yaw = angle(pose.yaw + (direction < 0 ? kPi : 0.0));
  point.speed = speed;
  point.gear = 3;  // Polynomial algorithms use the direction of motion as yaw.
  return point;
}

bool freeFootprint(const Pose &pose, const Grid &map, const Config &config) {
  const double c = std::cos(map.origin.yaw), s = std::sin(map.origin.yaw);
  const double dx = pose.x - map.origin.x, dy = pose.y - map.origin.y;
  const double x = c * dx + s * dy, y = -s * dx + c * dy;
  const double yaw = pose.yaw - map.origin.yaw;
  const double cy = std::cos(yaw), sy = std::sin(yaw);
  const double front = config.body_front + config.safety_margin;
  const double rear = config.body_rear + config.safety_margin;
  const double width = config.half_width + config.safety_margin;
  double min_x = x, max_x = x, min_y = y, max_y = y;
  for (double longitudinal : {-rear, front}) {
    for (double lateral : {-width, width}) {
      const double px = x + cy * longitudinal - sy * lateral;
      const double py = y + sy * longitudinal + cy * lateral;
      min_x = std::min(min_x, px); max_x = std::max(max_x, px);
      min_y = std::min(min_y, py); max_y = std::max(max_y, py);
    }
  }
  if (min_x < 0.0 || min_y < 0.0 || max_x >= map.width * map.resolution ||
      max_y >= map.height * map.resolution) {
    return false;
  }
  const int col0 = static_cast<int>(min_x / map.resolution);
  const int col1 = static_cast<int>(max_x / map.resolution);
  const int row0 = static_cast<int>(min_y / map.resolution);
  const int row1 = static_cast<int>(max_y / map.resolution);
  // Circumscribed cell circles conservatively cover cell/rectangle intersections.
  const double radius = map.resolution * std::sqrt(0.5);
  for (int row = row0; row <= row1; ++row) {
    for (int col = col0; col <= col1; ++col) {
      const int value = map.data[static_cast<std::size_t>(row) * map.width + col];
      if (value >= 0 && value < 50) { continue; }
      const double gx = (col + 0.5) * map.resolution - x;
      const double gy = (row + 0.5) * map.resolution - y;
      const double bx = cy * gx + sy * gy, by = -sy * gx + cy * gy;
      if (bx >= -rear - radius && bx <= front + radius &&
          std::abs(by) <= width + radius) {
        return false;
      }
    }
  }
  return true;
}

bool validSegment(const std::vector<Point> &path, const Grid &map, const Config &config) {
  if (path.empty()) { return false; }
  if (!freeFootprint(path.front().pose, map, config)) { return false; }
  for (std::size_t i = 1; i < path.size(); ++i) {
    const auto &a = path[i - 1].pose;
    const auto &b = path[i].pose;
    const double dyaw = angle(b.yaw - a.yaw);
    const double distance = std::hypot(b.x - a.x, b.y - a.y);
    const double max_curvature = std::tan(config.max_steering) / config.wheelbase;
    const double motion_yaw = a.yaw + dyaw * 0.5 + (config.direction < 0 ? kPi : 0.0);
    if (distance < 1e-6 || std::abs(dyaw) > distance * max_curvature + 1e-4 ||
        std::abs(angle(std::atan2(b.y - a.y, b.x - a.x) - motion_yaw)) > 0.01) {
      return false;
    }
    const double body_radius = std::hypot(
      std::max(config.body_front, config.body_rear), config.half_width);
    const double sweep = std::hypot(b.x - a.x, b.y - a.y) + body_radius * std::abs(dyaw);
    const int steps = std::max(1, static_cast<int>(std::ceil(sweep / (map.resolution * 0.25))));
    for (int j = 1; j <= steps; ++j) {
      const double ratio = static_cast<double>(j) / steps;
      const Pose pose{a.x + ratio * (b.x - a.x), a.y + ratio * (b.y - a.y),
                      a.yaw + ratio * dyaw};
      if (!freeFootprint(pose, map, config)) { return false; }
    }
  }
  return true;
}

bool appendNative(const std::vector<NativePoint> &points, const Config &config,
                  std::vector<Point> &output) {
  if (points.empty()) { return false; }
  for (const auto &point : points) {
    const Pose pose{point.x, point.y,
      angle(point.yaw - (config.direction < 0 ? kPi : 0.0))};
    // Matches the existing steer-drive/MPC convention: yaw_dot = v*tan(phi)/L.
    const double steering = std::atan(config.direction * config.wheelbase * point.curve);
    if (!finite(pose) || !std::isfinite(steering) || !std::isfinite(point.speed) ||
        std::abs(steering) > config.max_steering || point.speed < 0.0) {
      return false;
    }
    if (!output.empty() && std::hypot(pose.x - output.back().pose.x,
                                    pose.y - output.back().pose.y) < 1e-6) {
      continue;
    }
    output.push_back({pose, steering, config.direction * std::min(point.speed, config.speed)});
  }
  return true;
}
}  // namespace

Result planPickup(const Pose &start, const Pose &goal, const Grid &map, const Config &config) {
  const auto fail = [](const std::string &reason) { return Result{false, reason, {}}; };
  const std::size_t cells = static_cast<std::size_t>(map.width) * map.height;
  if (!map.width || !map.height || cells > 16000000 || map.data.size() != cells ||
      !std::isfinite(map.resolution) || map.resolution < 0.01 || !finite(map.origin) ||
      !finite(start) || !finite(goal)) {
    return fail("invalid map or pose");
  }
  for (double value : {config.wheelbase, config.max_steering, config.speed,
       config.insertion_distance, config.body_front, config.body_rear, config.half_width,
       config.max_acceleration, config.max_jerk, config.max_time}) {
    if (!std::isfinite(value) || value <= 0.0) { return fail("invalid configuration"); }
  }
  if ((config.direction != -1 && config.direction != 1) ||
      !std::isfinite(config.safety_margin) || config.safety_margin < 0.0 ||
      config.max_steering >= kPi / 2.0 || config.max_time < 5.0 || config.max_time > 120.0) {
    return fail("invalid configuration");
  }
  const Pose alignment{goal.x - config.direction * config.insertion_distance * std::cos(goal.yaw),
                       goal.y - config.direction * config.insertion_distance * std::sin(goal.yaw),
                       goal.yaw};
  if (!freeFootprint(start, map, config) || !freeFootprint(goal, map, config) ||
      !freeFootprint(alignment, map, config)) {
    return fail("pickup footprint is blocked or outside the map");
  }
  try {
    YAML::Node yaml;
    yaml["default_speed"] = config.speed;
    yaml["MIN_T"] = 5.0;
    yaml["MAX_T"] = config.max_time;
    yaml["max_accel"] = config.max_acceleration;
    yaml["max_jerk"] = config.max_jerk;
    yaml["dt"] = 0.02;
    yaml["spacing"] = std::min(0.05, map.resolution * 0.5);
    yaml["output_tf_frame"] = 0;
    yaml["use_target_speed"] = true;
    agv::local_planning::QuinticPolynomialPlanner approach;
    agv::local_planning::CubicPolynomialPlanner insertion;
    if (approach.init(yaml) || insertion.init(yaml)) { return fail("planner initialization failed"); }
    std::vector<Point> path;
    const auto align = nativePoint(alignment, config.speed, config.direction);
    if (std::hypot(start.x - alignment.x, start.y - alignment.y) > 1e-4) {
      // Nonzero boundary speed constrains the tangent; execution starts from rest
      // using the existing trajectory timing, independently of polynomial time.
      if (approach.process(nativePoint(start, config.speed, config.direction), align) != 0) {
        return fail("approach motion constraints are infeasible");
      }
      if (!appendNative(std::any_cast<std::vector<NativePoint>>(approach.GetData("trajectory")),
                        config, path)) {
        return fail("invalid or untrackable approach path");
      }
      if (std::hypot(path.back().pose.x - alignment.x, path.back().pose.y - alignment.y) > 0.02) {
        return fail("approach endpoint mismatch");
      }
      path.back().pose = alignment;
      path.back().steering = 0.0;
    } else if (std::abs(angle(start.yaw - alignment.yaw)) > 0.01) {
      return fail("vehicle is not aligned for insertion");
    }
    if (insertion.process(align, nativePoint(goal, 0.0, config.direction)) != 0) {
      return fail("insertion motion constraints are infeasible");
    }
    if (!appendNative(std::any_cast<std::vector<NativePoint>>(insertion.GetData("trajectory")),
                      config, path) || path.size() < 2) {
      return fail("invalid insertion path");
    }
    if (std::hypot(path.back().pose.x - goal.x, path.back().pose.y - goal.y) > 0.02) {
      return fail("insertion endpoint mismatch");
    }
    path.front().pose = start;
    path.back().pose = goal;
    path.back().speed = 0.0;
    path.back().steering = 0.0;
    if (!validSegment(path, map, config)) {
      return fail("pickup geometry is untrackable or its swept footprint is blocked");
    }
    return {true, {}, std::move(path)};
  } catch (const std::exception &error) {
    return fail(std::string("pickup planning failed: ") + error.what());
  }
}
}  // namespace agv_nav_local_pickup
