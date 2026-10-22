#include "agv_local_planning/algo/local_planning/cubic_polynomial_planner/cubic_polynomial_planner.h"
#include <cmath>
#include <iostream>
#include <limits>

AGV_LOCAL_PLANNING_LIB_NAMESPACE_BEGIN

using SizeType = std::size_t;

int CubicPolynomialPlanner::init(const YAML::Node& config) {
  try {
    default_speed_ = config["default_speed"].as<double>();
    use_target_speed_ = config["use_target_speed"].as<bool>(false);
    MAX_T = config["MAX_T"].as<double>();
    MIN_T = config["MIN_T"].as<double>();
    max_accel = config["max_accel"].as<double>();
    max_jerk = config["max_jerk"].as<double>();
    dt = config["dt"].as<double>();
    spacing = config["spacing"].as<double>();
    output_tf_frame = config["output_tf_frame"].as<int>();
  }
  catch (YAML::InvalidNode e) {
    NTWARNING << "load config failed and use default value" ;
    //using default value
    MAX_T = 100.0;
    MIN_T = 5.0;
    max_accel = 1.0;
    max_jerk = 0.5;
    dt = 0.1;
    spacing = 0.2;
    default_speed_ = 1.0;
    output_tf_frame = 0;
  }
  return 0;
}

int CubicPolynomialPlanner::process() {
  return process(current_pose_, target_pose_);
}

int CubicPolynomialPlanner::process(const PosePoint& current_pose,const PosePoint& target_pose) {
  current_pose_ = current_pose;
  target_pose_ = target_pose;
  auto param = datatransform(current_pose, target_pose);
  sx = param[0];
  sy = param[1];
  syaw = param[2];
  sv = param[3];
  gx = param[4];
  gy = param[5];
  gyaw = param[6];
  // 默认沿用原速度约定，叉取插入可显式指定终点速度。
  gv = use_target_speed_ ? target_pose.speed : default_speed_;
  Trajectory traj = plan();
  trajectory_.clear();
  if (traj.x.empty()) {
    return 1;
  }
  ResampledPath resampled_path = resample_path(traj.x, traj.y, traj.v, traj.a, traj.yaw, traj.curve);
  LocalPlannerOutput output = datatransform(resampled_path);
  trajectory_ = output.trajectory.trajectory;
  return 0;
}

std::any CubicPolynomialPlanner::GetData(const std::string& key) {
  return trajectory_;
}

CubicPolynomialPlanner::Trajectory CubicPolynomialPlanner::plan() {
  // 三次多项式仅分解起终点速度（无加速度边界条件）
  double vxs = sv * cos(syaw);
  double vys = sv * sin(syaw);
  double vxg = gv * cos(gyaw);
  double vyg = gv * sin(gyaw);

  Trajectory traj;
  bool path_found = false;

  for (double T = MIN_T; T <= MAX_T; T += MIN_T) {
      CubicPolynomial xcp(sx, vxs, gx, vxg, T);
      CubicPolynomial ycp(sy, vys, gy, vyg, T);

      traj.time.clear();
      traj.x.clear();
      traj.y.clear();
      traj.yaw.clear();
      traj.v.clear();
      traj.a.clear();
      traj.j.clear();
      traj.curve.clear();
      for (double t = 0.0; t <= T ; t += dt) {
          traj.time.push_back(t);
          traj.x.push_back(xcp.calc_point(t));
          traj.y.push_back(ycp.calc_point(t));

          double vx = xcp.calc_first_derivative(t);
          double vy = ycp.calc_first_derivative(t);
          double v = hypot(vx, vy);
          double yaw = atan2(vy, vx);
          traj.v.push_back(v);
          traj.yaw.push_back(yaw);

          double ax = xcp.calc_second_derivative(t);
          double ay = ycp.calc_second_derivative(t);
          double a = hypot(ax, ay);
          if (traj.v.size() >= 2 && (traj.v.back() - traj.v[traj.v.size() - 2] < 0.0)) {
              a *= -1;
          }
          traj.a.push_back(a);

          double jx = xcp.calc_third_derivative(t);
          double jy = ycp.calc_third_derivative(t);
          double j = hypot(jx, jy);
          if (traj.a.size() >= 2 && (traj.a.back() - traj.a[traj.a.size() - 2] < 0.0)) {
              j *= -1;
          }
          traj.j.push_back(j);

          double curvature = v > 1e-6 ? (vx * ay - vy * ax) / pow(v, 3) : 0.0;
          traj.curve.push_back(curvature);
      }

      // Check constraints
      bool accel_ok = true;
      bool jerk_ok = true;

      for (double a : traj.a) {
          if (abs(a) > max_accel) {
              accel_ok = false;
              break;
          }
      }

      for (double j : traj.j) {
          if (abs(j) > max_jerk) {
              jerk_ok = false;
              break;
          }
      }

      if (accel_ok && jerk_ok) {
          path_found = true;
          break;
      }
  }
  if (!path_found) {
      NTERROR << "Failed to find a feasible path" ;
      return {};
  }

  return traj;
}

CubicPolynomialPlanner::ResampledPath CubicPolynomialPlanner::resample_path(const std::vector<double>& rx, const std::vector<double>& ry, const std::vector<double>& rv, const std::vector<double>& ra, const std::vector<double>& ryaw, const std::vector<double>& rcurve) {

  if (rx.size() != ry.size()) {
      NTERROR << "rx.size() != ry.size()" ;
  }
  if (spacing <= 0) {
      NTERROR << "param spacin <= 0" ;
      spacing = 0.2;
  }
  // Calculate cumulative distances
  std::vector<double> distances = {0.0};
  for (size_t i = 1; i < rx.size(); ++i) {
      double dx = rx[i] - rx[i - 1];
      double dy = ry[i] - ry[i - 1];
      distances.push_back(distances.back() + hypot(dx, dy));
  }
  double total_length = distances.back();
  if (total_length == 0) {
      return {rx, ry, rv, ra, ryaw, rcurve, rx.size()};
  }

  // Generate equally spaced points
  std::vector<double> resampled_rx = {rx[0]};
  std::vector<double> resampled_ry = {ry[0]};
  std::vector<double> resampled_rv = {rv[0]};
  std::vector<double> resampled_ra = {ra[0]};
  std::vector<double> resampled_ryaw = {syaw};
  std::vector<double> resampled_rcurve = {rcurve[0]};

  for (double current_dist = spacing; current_dist < total_length; current_dist += spacing) {
      // Find the segment where current_dist lies
      size_t i = 0;
      while (i < distances.size() - 1 && distances[i + 1] < current_dist) {
          ++i;
      }

      // Linear interpolation
      double segment_length = distances[i + 1] - distances[i];
      if (segment_length > 0) {
          double ratio = (current_dist - distances[i]) / segment_length;
          double x = rx[i] + ratio * (rx[i + 1] - rx[i]);
          double y = ry[i] + ratio * (ry[i + 1] - ry[i]);
          double v = rv[i] + ratio * (rv[i + 1] - rv[i]);
          double v_decreasing = v * (1 - (current_dist / total_length));
          double a = ra[i] + ratio * (ra[i + 1] - ra[i]);
          double curve = rcurve[i] + ratio * (rcurve[i + 1] - rcurve[i]);
          resampled_rx.push_back(x);
          resampled_ry.push_back(y);
          resampled_rv.push_back(v_decreasing);
          resampled_ra.push_back(a);
          resampled_ryaw.push_back(atan2(ry[i + 1] - ry[i], rx[i + 1] - rx[i]));
          resampled_rcurve.push_back(curve);
      }
  }

  // Ensure the goal point is included
  if (hypot(resampled_rx.back() - rx.back(), resampled_ry.back() - ry.back()) > 1e-6) {
      resampled_rx.push_back(rx.back());
      resampled_ry.push_back(ry.back());
      resampled_rv.push_back(0.0);
      resampled_ra.push_back(ra.back());
      resampled_ryaw.push_back(gyaw);
      resampled_rcurve.push_back(rcurve.back());
  }
  return {resampled_rx, resampled_ry, resampled_rv, resampled_ra, resampled_ryaw, resampled_rcurve, resampled_rx.size()};
}

std::vector<double> CubicPolynomialPlanner::datatransform(const PosePoint& current_pose, const PosePoint& target_pose) {
  // test 无需转全局
  double target_x_global = target_pose.x;
  double target_y_global = target_pose.y;
  double target_yaw_global = target_pose.yaw;

  // 将全局坐标的起点和终点转换到车身坐标系（起点为原点）
  double dx = target_x_global - current_pose.x;
  double dy = target_y_global - current_pose.y;
  double gx_local = dx * cos(current_pose.yaw) + dy * sin(current_pose.yaw);
  double gy_local = -dx * sin(current_pose.yaw) + dy * cos(current_pose.yaw);
  double gyaw_local = normalize_angle(target_yaw_global - current_pose.yaw);

  // 返回车身坐标系下的状态（三次多项式：位置 + 速度，不含加速度）
  return {
  0.0, 0.0, 0.0, current_pose.speed, gx_local, gy_local, gyaw_local
  };
}

double CubicPolynomialPlanner::normalize_angle(double angle) {
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

LocalPlannerOutput CubicPolynomialPlanner::datatransform(const ResampledPath& path) {
  if (path.x.size() > static_cast<size_t>(std::numeric_limits<int64_t>::max())) {
    NTERROR << "path.x.size() > static_cast<size_t>(std::numeric_limits<int64_t>::max())" ;
  }

  if (output_tf_frame == 0) {
    LocalTrajectory trajectory;
    bool success = true;
    std::string message = "";
    trajectory.trajectory.clear();
    PosePoint point;
    trajectory.points_cnt = static_cast<int64_t>(path.x.size());
    trajectory.replan_counter = 0; //todo
    for (size_t i = 0; i < path.x.size(); ++i) {
      // 车身坐标 → 全局坐标
      double x_global = current_pose_.x + path.x[i] * cos(current_pose_.yaw) - path.y[i] * sin(current_pose_.yaw);
      double y_global = current_pose_.y + path.x[i] * sin(current_pose_.yaw) + path.y[i] * cos(current_pose_.yaw);
      double yaw_global = normalize_angle(path.yaw[i] + current_pose_.yaw);

      point.x = x_global;
      point.y = y_global;
      point.yaw = yaw_global;
      point.pitch = 0.0;
      point.roll = 0.0;
      point.speed = path.v[i];
      point.curve = path.curve[i];
      point.acc = path.a[i];
      point.gear = 3; //todo 默认D档
      trajectory.trajectory.push_back(point);
    }
    NTTRACE<<"path size:"<<trajectory.trajectory.size();
  return {trajectory, success, message};
  }

  if (output_tf_frame == 1) {
    LocalTrajectory trajectory;
    bool success = true;
    std::string message = "";
    trajectory.trajectory.clear();
    PosePoint point;
    trajectory.points_cnt = static_cast<int64_t>(path.x.size());
    trajectory.replan_counter = 0; //todo

    for (size_t i = 0; i < path.x.size(); ++i) {
      point.x = path.x[i];
      point.y = path.y[i];
      point.z = 0.0;
      point.yaw = path.yaw[i];
      point.pitch = 0.0;
      point.roll = 0.0;
      point.speed = path.v[i];
      point.curve = path.curve[i];
      point.acc = path.a[i];
      point.gear = 3; //todo 默认D档
      trajectory.trajectory.push_back(point);
    }
    NTTRACE<<"path size:"<<trajectory.trajectory.size();
  return {trajectory, success, message};
  }

  // error
  LocalTrajectory trajectory;
  memset(&trajectory, 0, sizeof(trajectory));
  return {trajectory, false, "error"};
}


CubicPolynomialPlanner::CubicPolynomial::CubicPolynomial(double xs, double vxs, double xe, double vxe, double time) {
  // 三次多项式系数闭式解：
  //   p(t)   = a0 + a1·t + a2·t² + a3·t³
  //   边界条件：p(0)=xs, p'(0)=vxs, p(T)=xe, p'(T)=vxe
  a0 = xs;
  a1 = vxs;
  a2 = 3.0 * (xe - xs) / (time * time) - (2.0 * vxs + vxe) / time;
  a3 = (vxs + vxe) / (time * time) - 2.0 * (xe - xs) / (time * time * time);
}

double CubicPolynomialPlanner::CubicPolynomial::calc_point(double t) {
  return a0 + a1 * t + a2 * pow(t, 2) + a3 * pow(t, 3);
}
double CubicPolynomialPlanner::CubicPolynomial::calc_first_derivative(double t) {
  return a1 + 2.0 * a2 * t + 3.0 * a3 * pow(t, 2);
}
double CubicPolynomialPlanner::CubicPolynomial::calc_second_derivative(double t) {
  return 2.0 * a2 + 6.0 * a3 * t;
}
double CubicPolynomialPlanner::CubicPolynomial::calc_third_derivative(double t) {
  return 6.0 * a3;
}

AGV_LOCAL_PLANNING_LIB_NAMESPACE_END
