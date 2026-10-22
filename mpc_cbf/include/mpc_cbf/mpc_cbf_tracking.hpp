#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

namespace mpc_cbf
{
using State = std::array<double, 3>;  // Front axle x, y, body yaw.
using Control = std::array<double, 2>;  // Signed speed, rear steering angle.

struct TrackingPoint
{
  double x, y, yaw, speed, curve;
  uint8_t gear;
};

struct ReferencePoint
{
  State state{};
  Control input{};
  Control speed_limits{};
};

struct MpcCbfConfig
{
  double wheelbase = 2.0;
  double dt = 0.1;
  int horizon = 20;
  double max_speed = 0.4;
  double max_steering_angle = 0.7853981633974483;
  double stop_distance = 0.3;
  double goal_tolerance = 0.03;
};

// Native CasADi/IPOPT MPC tracking. Legacy class names are kept for compatibility.
// The public interface contains no CasADi types and requires no ROS or Python.
class MpcCbfTracking
{
public:
  explicit MpcCbfTracking(const MpcCbfConfig& config = {});
  ~MpcCbfTracking();

  Control solve(const State& state, const std::vector<TrackingPoint>& points);
  Control stop(const char* reason = "stopped");
  const char* status() const;
  const MpcCbfConfig& config() const { return config_; }

  static State step(const State& state, const Control& input, const MpcCbfConfig& config);
  static std::vector<ReferencePoint> sampleReference(
    const std::vector<TrackingPoint>& points, const State& state, const MpcCbfConfig& config);

private:
  struct Impl;
  MpcCbfConfig config_;
  std::unique_ptr<Impl> impl_;
};
}  // namespace mpc_cbf
