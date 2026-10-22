#include "mpc_cbf/mpc_cbf_tracking.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include <casadi/casadi.hpp>

namespace mpc_cbf
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
const double kInfinity = std::numeric_limits<double>::infinity();

bool finite(const State& state)
{
  return std::all_of(state.begin(), state.end(), [](double v) { return std::isfinite(v); });
}

void validateConfig(const MpcCbfConfig& config)
{
  for (double v : {config.wheelbase, config.dt, config.max_speed, config.max_steering_angle,
                   config.stop_distance, config.goal_tolerance}) {
    if (!std::isfinite(v) || v <= 0) throw std::invalid_argument("MPC parameters must be positive and finite");
  }
  if (config.horizon < 2 || config.max_steering_angle >= kPi / 2) {
    throw std::invalid_argument("Invalid MPC horizon or steering limit");
  }
}

int direction(const TrackingPoint& point)
{
  return point.gear == 1 || point.speed < 0 ? -1 : 1;
}

}  // namespace

State MpcCbfTracking::step(const State& state, const Control& input, const MpcCbfConfig& config)
{
  return {state[0] + config.dt * input[0] * std::cos(state[2]),
          state[1] + config.dt * input[0] * std::sin(state[2]),
          state[2] - config.dt * input[0] * std::tan(input[1]) / config.wheelbase};
}

std::vector<ReferencePoint> MpcCbfTracking::sampleReference(
  const std::vector<TrackingPoint>& points, const State& state, const MpcCbfConfig& config)
{
  if (points.empty() || !finite(state)) throw std::invalid_argument("Invalid trajectory or state");
  for (const auto& point : points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.yaw)
        || !std::isfinite(point.speed) || !std::isfinite(point.curve)) {
      throw std::invalid_argument("Trajectory contains non-finite values");
    }
  }
  std::vector<ReferencePoint> reference(config.horizon + 1);
  std::vector<double> arc(points.size(), 0.0), yaw(points.size());
  yaw[0] = points[0].yaw;
  for (size_t i = 1; i < points.size(); ++i) {
    arc[i] = arc[i - 1] + std::hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
    yaw[i] = yaw[i - 1] + std::remainder(points[i].yaw - points[i - 1].yaw, 2 * kPi);
  }
  if (points.size() == 1 || arc.back() < 1e-9) {
    for (auto& ref : reference) ref.state = {points[0].x, points[0].y, points[0].yaw};
    return reference;
  }
  size_t nearest = 0;
  double best = kInfinity, distance = 0.0;
  for (size_t i = 0; i + 1 < points.size(); ++i) {
    const double dx = points[i + 1].x - points[i].x;
    const double dy = points[i + 1].y - points[i].y;
    const double ratio = std::clamp(((state[0] - points[i].x) * dx + (state[1] - points[i].y) * dy)
                                  / std::max(dx * dx + dy * dy, 1e-12), 0.0, 1.0);
    const double error = std::hypot(points[i].x + ratio * dx - state[0], points[i].y + ratio * dy - state[1]);
    if (error < best) {
      best = error;
      nearest = i;
      distance = arc[i] + ratio * (arc[i + 1] - arc[i]);
    }
  }
  const int sign = direction(points[nearest]);
  const bool valid_gear = points[nearest].gear == 1 || points[nearest].gear == 3;
  size_t end = points.size() - 1;
  for (size_t i = nearest + 1; i < points.size(); ++i) {
    if ((points[i].gear != 1 && points[i].gear != 3) || direction(points[i]) != sign) {
      end = i - 1;
      break;
    }
  }
  // upper_bound also skips duplicate arc coordinates, as numpy.interp did.
  auto sample = [&](double s) {
    if (s >= arc.back()) {
      const auto& last = points.back();
      return TrackingPoint{last.x, last.y, yaw.back(), last.speed, last.curve, points[nearest].gear};
    }
    size_t i = static_cast<size_t>(std::upper_bound(arc.begin(), arc.end(), s) - arc.begin());
    if (i == 0) i = 1;
    if (i >= points.size()) i = points.size() - 1;
    const double ratio = std::clamp((s - arc[i - 1]) / std::max(arc[i] - arc[i - 1], 1e-12), 0.0, 1.0);
    auto lerp = [ratio](double a, double b) { return a + ratio * (b - a); };
    return TrackingPoint{lerp(points[i - 1].x, points[i].x), lerp(points[i - 1].y, points[i].y),
                         lerp(yaw[i - 1], yaw[i]), lerp(points[i - 1].speed, points[i].speed),
                         lerp(points[i - 1].curve, points[i].curve), points[nearest].gear};
  };
  const double yaw_shift = 2 * kPi * std::round((state[2] - sample(distance).yaw) / (2 * kPi));
  for (auto& ref : reference) {
    const auto point = sample(distance);
    ref.state = {point.x, point.y, point.yaw + yaw_shift};
    double speed = std::min(std::abs(point.speed), config.max_speed);
    if (distance < 1e-9 && std::abs(points[0].speed) < 1e-9 && end > 0) {
      speed = std::min(std::abs(points[1].speed), config.max_speed);
    }
    const double remaining = std::max(arc[end] - distance, 0.0);
    speed *= std::min(1.0, remaining / config.stop_distance);
    if (!valid_gear || remaining <= config.goal_tolerance) speed = 0.0;
    ref.input = {sign * speed, -std::atan(config.wheelbase * point.curve)};
    ref.speed_limits = sign < 0 ? Control{-speed, 0} : Control{0, speed};
    distance = std::min(distance + speed * config.dt, arc[end]);
  }
  return reference;
}

struct MpcCbfTracking::Impl
{
  casadi::Function solver;
  std::vector<double> lower_x, upper_x, lower_g, upper_g, guess;
  Control previous_input{};
  bool initialized = false;
  std::string status = "stopped";

  explicit Impl(const MpcCbfConfig& config)
  {
    using casadi::SX;
    using casadi::Slice;
    const int n = config.horizon;
    const SX x = SX::sym("x", 3, n + 1);
    const SX u = SX::sym("u", 2, n);
    // Measured state; (goal, input reference, speed limits) per step;
    // previous accepted input.
    const int previous_offset = 3 + 7 * (n + 1);
    const SX p = SX::sym("p", previous_offset + 2);
    const SX variables = SX::vertcat({SX::reshape(x, 3 * (n + 1), 1), SX::reshape(u, 2 * n, 1)});
    std::vector<SX> constraints;
    auto addConstraint = [&](const SX& expression, double lower, double upper) {
      constraints.push_back(expression);
      for (casadi_int i = 0; i < expression.numel(); ++i) {
        lower_g.push_back(lower);
        upper_g.push_back(upper);
      }
    };
    addConstraint(x(Slice(), 0) - p(Slice(0, 3)), 0, 0);
    SX cost = 0;
    for (int k = 0; k <= n; ++k) {
      const int ref = 3 + 7 * k;
      const SX dx = x(0, k) - p(ref);
      const SX dy = x(1, k) - p(ref + 1);
      const SX angle = x(2, k) - p(ref + 2);
      const SX yaw_error = atan2(sin(angle), cos(angle));
      cost += 50 * (dx * dx + dy * dy) + 8 * yaw_error * yaw_error;
      if (k == n) break;
      const SX speed = u(0, k), steering = u(1, k), yaw = x(2, k);
      const SX next = SX::vertcat({x(0, k) + config.dt * speed * cos(yaw),
                                  x(1, k) + config.dt * speed * sin(yaw),
                                  yaw - config.dt * speed * tan(steering) / config.wheelbase});
      addConstraint(x(Slice(), k + 1) - next, 0, 0);
      addConstraint(speed - p(ref + 5), 0, kInfinity);
      addConstraint(p(ref + 6) - speed, 0, kInfinity);
      const SX speed_error = speed - p(ref + 3), steering_error = steering - p(ref + 4);
      const SX last_speed = k == 0 ? SX(p(previous_offset)) : SX(u(0, k - 1));
      const SX last_steering = k == 0 ? SX(p(previous_offset + 1)) : SX(u(1, k - 1));
      const SX dv = speed - last_speed, dd = steering - last_steering;
      cost += 5 * speed_error * speed_error + 0.2 * steering_error * steering_error
              + 0.5 * dv * dv + dd * dd;
    }
    lower_x.assign(variables.numel(), -kInfinity);
    upper_x.assign(variables.numel(), kInfinity);
    const int controls = 3 * (n + 1);
    for (int k = 0; k < n; ++k) {
      lower_x[controls + 2 * k] = -config.max_speed;
      upper_x[controls + 2 * k] = config.max_speed;
      lower_x[controls + 2 * k + 1] = -config.max_steering_angle;
      upper_x[controls + 2 * k + 1] = config.max_steering_angle;
    }
    casadi::Dict options{{"print_time", false}, {"ipopt.print_level", 0}, {"ipopt.sb", "yes"},
                         {"ipopt.max_iter", 100}, {"ipopt.tol", 1e-8}, {"ipopt.max_cpu_time", config.dt}};
    solver = casadi::nlpsol("forklift_mpc", "ipopt",
      casadi::SXDict{{"x", variables}, {"p", p}, {"f", cost}, {"g", SX::vertcat(constraints)}}, options);
    guess.resize(variables.numel(), 0.0);
  }
};

MpcCbfTracking::MpcCbfTracking(const MpcCbfConfig& config) : config_(config)
{
  validateConfig(config_);
  impl_ = std::make_unique<Impl>(config_);
}

MpcCbfTracking::~MpcCbfTracking() = default;

const char* MpcCbfTracking::status() const { return impl_->status.c_str(); }

Control MpcCbfTracking::stop(const char* reason)
{
  impl_->status = reason;
  impl_->initialized = false;
  impl_->previous_input = {0, 0};
  return {0, 0};
}

Control MpcCbfTracking::solve(const State& state, const std::vector<TrackingPoint>& points)
{
  const auto started = std::chrono::steady_clock::now();
  if (!finite(state)) return stop("invalid_state");
  if (points.empty()) return stop("empty_trajectory");
  try {
    const auto reference = sampleReference(points, state, config_);
    if (std::max(std::abs(reference[0].speed_limits[0]), std::abs(reference[0].speed_limits[1])) < 1e-9) return stop();
    std::vector<double> parameters(state.begin(), state.end());
    for (const auto& ref : reference) {
      parameters.insert(parameters.end(), ref.state.begin(), ref.state.end());
      parameters.insert(parameters.end(), ref.input.begin(), ref.input.end());
      parameters.insert(parameters.end(), ref.speed_limits.begin(), ref.speed_limits.end());
    }
    parameters.insert(parameters.end(), impl_->previous_input.begin(), impl_->previous_input.end());
    if (!impl_->initialized) {
      std::fill(impl_->guess.begin(), impl_->guess.end(), 0.0);
      for (int k = 0; k <= config_.horizon; ++k) {
        std::copy(state.begin(), state.end(), impl_->guess.begin() + 3 * k);
      }
    }
    const auto solution = impl_->solver(casadi::DMDict{{"x0", casadi::DM(impl_->guess)},
      {"p", casadi::DM(parameters)}, {"lbx", casadi::DM(impl_->lower_x)}, {"ubx", casadi::DM(impl_->upper_x)},
      {"lbg", casadi::DM(impl_->lower_g)}, {"ubg", casadi::DM(impl_->upper_g)}});
    if (!impl_->solver.stats().at("success").to_bool()) return stop("solver_failed");
    const auto values = solution.at("x").nonzeros();
    const auto constraints = solution.at("g").nonzeros();
    for (size_t i = 0; i < constraints.size(); ++i) {
      if (!std::isfinite(constraints[i]) || constraints[i] < impl_->lower_g[i] - 1e-6
          || constraints[i] > impl_->upper_g[i] + 1e-6) return stop("constraint_violation");
    }
    if (!std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); })) return stop("invalid_solution");
    const int controls = 3 * (config_.horizon + 1);
    Control command{std::clamp(values[controls], reference[0].speed_limits[0], reference[0].speed_limits[1]),
                    std::clamp(values[controls + 1], -config_.max_steering_angle, config_.max_steering_angle)};
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count() > config_.dt) return stop("solver_deadline_exceeded");
    // Shift the previous feasible horizon as a warm start. No history accumulates.
    for (int k = 0; k <= config_.horizon; ++k) {
      for (int i = 0; i < 3; ++i) impl_->guess[3 * k + i] = values[3 * std::min(k + 1, config_.horizon) + i];
    }
    for (int k = 0; k < config_.horizon; ++k) {
      for (int i = 0; i < 2; ++i) impl_->guess[controls + 2 * k + i] = values[controls + 2 * std::min(k + 1, config_.horizon - 1) + i];
    }
    impl_->previous_input = command;
    impl_->initialized = true;
    impl_->status = "optimal";
    return command;
  } catch (const std::exception&) {
    return stop("invalid_input_or_solver_error");
  }
}
}  // namespace mpc_cbf
