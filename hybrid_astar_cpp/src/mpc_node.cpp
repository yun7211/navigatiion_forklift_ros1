#include "hybrid_astar_cpp/mpc_node.hpp"

#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <algorithm>
#include <cmath>
#include <limits>

namespace {
inline double wrapAngle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

int inferDirectionSign(const MpcController::State& pose,
                       const MpcController::State& next) {
    const double dx = next.x - pose.x;
    const double dy = next.y - pose.y;
    if (std::hypot(dx, dy) < 1e-6) return 1;

    const double forward_projection =
        std::cos(pose.yaw) * dx + std::sin(pose.yaw) * dy;
    return (forward_projection < -1e-4) ? -1 : 1;
}
}  // namespace

MpcNode::MpcNode(const ros::NodeHandle& nh, const ros::NodeHandle& private_nh) {
    // -------- Parameters --------
    MpcController::Params p;
    private_nh.param("mpc_horizon_N", p.horizon_N, 20);
    private_nh.param("mpc_dt", p.dt, 0.1);
    private_nh.param("wheelbase", p.wheelbase, 2.7);
    private_nh.param("mass", p.mass, 1500.0);
    private_nh.param("yaw_inertia", p.yaw_inertia, 2250.0);
    private_nh.param("lf", p.lf, 1.2);
    private_nh.param("lr", p.lr, 1.5);
    private_nh.param("Cf", p.Cf, 60000.0);
    private_nh.param("Cr", p.Cr, 60000.0);
    private_nh.param("vx_eps", p.vx_eps, 0.5);
    private_nh.param("slip_angle_limit", p.slip_angle_limit, 0.5);
    private_nh.param("tire_force_limit", p.tire_force_limit, 8000.0);

    private_nh.param("q_x", p.q_x, 5.0);
    private_nh.param("q_y", p.q_y, 5.0);
    private_nh.param("q_yaw", p.q_yaw, 3.0);
    private_nh.param("q_v", p.q_vx, 1.0);
    private_nh.param("q_vx", p.q_vx, p.q_vx);
    private_nh.param("q_vy", p.q_vy, 0.5);
    private_nh.param("q_r", p.q_r, 0.5);

    private_nh.param("r_a", p.r_a, 0.1);
    private_nh.param("r_delta", p.r_delta, 1.0);

    private_nh.param("p_x", p.p_x, 50.0);
    private_nh.param("p_y", p.p_y, 50.0);
    private_nh.param("p_yaw", p.p_yaw, 10.0);
    private_nh.param("p_v", p.p_vx, 5.0);
    private_nh.param("p_vx", p.p_vx, p.p_vx);
    private_nh.param("p_vy", p.p_vy, 2.0);
    private_nh.param("p_r", p.p_r, 2.0);

    private_nh.param("a_min", p.a_min, -3.0);
    private_nh.param("a_max", p.a_max, 2.0);
    private_nh.param("delta_min", p.delta_min, -0.6);
    private_nh.param("delta_max", p.delta_max, 0.6);

    private_nh.param("fista_max_iter", p.max_iter, 200);
    private_nh.param("fista_tol", p.tol, 1e-4);

    mpc_ = std::make_unique<MpcController>(p);
    wheelbase_ = std::max(1e-3, p.wheelbase);
    private_nh.param("goal_reach_radius", goal_reach_radius_, 0.5);
    private_nh.param("goal_reach_speed", goal_reach_speed_, 0.3);

    // -------- Subscriptions --------
    std::string odom_topic, cmd_topic;
    private_nh.param<std::string>("odom_topic", odom_topic, "/odom");
    private_nh.param<std::string>("cmd_topic", cmd_topic, "/mpc_cmd");

    path_sub_ = nh.subscribe<nav_msgs::Path>(
        "astar_path", 10, &MpcNode::pathCallback, this);
    vel_sub_ = nh.subscribe<std_msgs::Float64MultiArray>(
        "astar_velocity_profile", 10, &MpcNode::velocityCallback, this);
    steer_sub_ = nh.subscribe<std_msgs::Float64MultiArray>(
        "astar_steering", 10, &MpcNode::steeringCallback, this);
    accel_sub_ = nh.subscribe<std_msgs::Float64MultiArray>(
        "astar_acceleration", 10, &MpcNode::accelerationCallback, this);
    odom_sub_ = nh.subscribe<nav_msgs::Odometry>(
        odom_topic, 10, &MpcNode::odomCallback, this);

    // -------- Publishers --------
    cmd_pub_       = nh.advertise<std_msgs::Float64MultiArray>(cmd_topic, 10);
    predicted_pub_ = nh.advertise<nav_msgs::Path>("mpc_predicted_path", 10);
    error_pub_     = nh.advertise<std_msgs::Float64MultiArray>("mpc_tracking_error", 10);
    reference_pub_ = nh.advertise<visualization_msgs::MarkerArray>("mpc_reference_window", 10);

    // -------- Control timer --------
    double rate_hz;
    private_nh.param("control_rate_hz", rate_hz, 20.0);
    rate_hz = std::max(1.0, rate_hz);
    control_dt_ = 1.0 / rate_hz;
    control_timer_ = nh.createTimer(ros::Duration(control_dt_), &MpcNode::controlTick, this);

    ROS_INFO(
        "Dynamic bicycle MPC node up: N=%d dt=%.3f rate=%.1fHz", p.horizon_N, p.dt, rate_hz);
}

// -------------------------------------------------------------------------
// Callbacks
// -------------------------------------------------------------------------
void MpcNode::pathCallback(const nav_msgs::PathConstPtr& msg) {
    std::lock_guard<std::mutex> lock(ref_mutex_);
    path_states_.clear();
    path_states_.reserve(msg->poses.size());
    path_direction_sign_.clear();
    path_direction_sign_.reserve(msg->poses.size());
    for (const auto& ps : msg->poses) {
        MpcController::State s;
        s.x   = ps.pose.position.x;
        s.y   = ps.pose.position.y;
        s.yaw = tf2::getYaw(ps.pose.orientation);
        s.vx  = 0.0;
        s.vy  = 0.0;
        s.r   = 0.0;
        path_states_.push_back(s);
    }
    path_direction_sign_.assign(path_states_.size(), 1);
    for (size_t i = 0; i + 1 < path_states_.size(); ++i) {
        path_direction_sign_[i] =
            inferDirectionSign(path_states_[i], path_states_[i + 1]);
    }
    if (path_direction_sign_.size() >= 2) {
        path_direction_sign_.back() = path_direction_sign_[path_direction_sign_.size() - 2];
    }
    path_frame_id_ = msg->header.frame_id;
    has_path_     = !path_states_.empty();
    has_vel_      = false;
    has_steer_    = false;
    has_accel_    = false;
    path_delta_ref_.clear();
    path_a_ref_.clear();
    goal_reached_ = false;

    flushCachedMessages();
}

void MpcNode::velocityCallback(const std_msgs::Float64MultiArrayConstPtr& msg) {
    std::lock_guard<std::mutex> lock(ref_mutex_);
    raw_vel_cache_.assign(msg->data.begin(), msg->data.end());
    if (!has_path_) return;
    const size_t n = std::min(raw_vel_cache_.size(), path_states_.size());
    for (size_t i = 0; i < n; ++i) {
        const int dir = (i < path_direction_sign_.size()) ? path_direction_sign_[i] : 1;
        path_states_[i].vx = static_cast<double>(dir) * std::abs(raw_vel_cache_[i]);
        path_states_[i].vy = 0.0;
    }
    updateReferenceYawRates();
    has_vel_ = (n == path_states_.size());
    rebuildTimeAxis();
}

void MpcNode::steeringCallback(const std_msgs::Float64MultiArrayConstPtr& msg) {
    std::lock_guard<std::mutex> lock(ref_mutex_);
    raw_steer_cache_.assign(msg->data.begin(), msg->data.end());
    path_delta_ref_.assign(msg->data.begin(), msg->data.end());
    const size_t n = std::min(path_delta_ref_.size(), path_direction_sign_.size());
    for (size_t i = 0; i < n; ++i) {
        path_delta_ref_[i] *= static_cast<double>(path_direction_sign_[i]);
    }
    updateReferenceYawRates();
    has_steer_ = !path_delta_ref_.empty();
}

void MpcNode::accelerationCallback(const std_msgs::Float64MultiArrayConstPtr& msg) {
    std::lock_guard<std::mutex> lock(ref_mutex_);
    raw_accel_cache_.assign(msg->data.begin(), msg->data.end());
    path_a_ref_.assign(msg->data.begin(), msg->data.end());
    const size_t n = std::min(path_a_ref_.size(), path_direction_sign_.size());
    for (size_t i = 0; i < n; ++i) {
        path_a_ref_[i] *= static_cast<double>(path_direction_sign_[i]);
    }
    has_accel_ = !path_a_ref_.empty();
}

void MpcNode::odomCallback(const nav_msgs::OdometryConstPtr& msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_state_.x   = msg->pose.pose.position.x;
    current_state_.y   = msg->pose.pose.position.y;
    current_state_.yaw = tf2::getYaw(msg->pose.pose.orientation);
    current_state_.vx  = msg->twist.twist.linear.x;
    current_state_.vy  = msg->twist.twist.linear.y;
    current_state_.r   = msg->twist.twist.angular.z;
    has_odom_ = true;
}

void MpcNode::flushCachedMessages() {
    if (!has_path_) return;

    if (!raw_vel_cache_.empty()) {
        const size_t n = std::min(raw_vel_cache_.size(), path_states_.size());
        for (size_t i = 0; i < n; ++i) {
            const int dir = (i < path_direction_sign_.size()) ? path_direction_sign_[i] : 1;
            path_states_[i].vx = static_cast<double>(dir) * std::abs(raw_vel_cache_[i]);
            path_states_[i].vy = 0.0;
        }
        has_vel_ = (n == path_states_.size());
    }

    if (!raw_steer_cache_.empty()) {
        path_delta_ref_.assign(raw_steer_cache_.begin(), raw_steer_cache_.end());
        const size_t n = std::min(path_delta_ref_.size(), path_direction_sign_.size());
        for (size_t i = 0; i < n; ++i)
            path_delta_ref_[i] *= static_cast<double>(path_direction_sign_[i]);
        has_steer_ = !path_delta_ref_.empty();
    }

    if (!raw_accel_cache_.empty()) {
        path_a_ref_.assign(raw_accel_cache_.begin(), raw_accel_cache_.end());
        const size_t n = std::min(path_a_ref_.size(), path_direction_sign_.size());
        for (size_t i = 0; i < n; ++i)
            path_a_ref_[i] *= static_cast<double>(path_direction_sign_[i]);
        has_accel_ = !path_a_ref_.empty();
    }

    if (has_vel_ && has_steer_) updateReferenceYawRates();
    rebuildTimeAxis();
}

void MpcNode::updateReferenceYawRates() {
    if (path_states_.empty() || path_delta_ref_.empty()) {
        for (auto& s : path_states_) {
            s.vy = 0.0;
            s.r = 0.0;
        }
        return;
    }

    for (size_t i = 0; i < path_states_.size(); ++i) {
        const size_t idx = std::min(i, path_delta_ref_.size() - 1);
        path_states_[i].vy = 0.0;
        path_states_[i].r = path_states_[i].vx * std::tan(path_delta_ref_[idx]) / wheelbase_;
    }
}

void MpcNode::rebuildTimeAxis() {
    const size_t n = path_states_.size();
    path_time_.assign(n, 0.0);
    if (n < 2) return;
    for (size_t i = 1; i < n; ++i) {
        const double ds = std::hypot(path_states_[i].x - path_states_[i-1].x,
                                     path_states_[i].y - path_states_[i-1].y);
        const double v1 = std::abs(path_states_[i-1].vx);
        const double v2 = std::abs(path_states_[i].vx);
        const double v_avg = std::max(0.1, 0.5 * (v1 + v2));
        path_time_[i] = path_time_[i-1] + ds / v_avg;
    }
}

bool MpcNode::buildReferenceHorizon(
    const MpcController::State& current,
    std::vector<MpcController::State>&   ref_x,
    std::vector<MpcController::Control>& ref_u)
{
    const int N  = mpc_->params().horizon_N;
    const double dt = mpc_->params().dt;

    int    i_cl  = 0;
    double d2_cl = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path_states_.size(); ++i) {
        const double dx = path_states_[i].x - current.x;
        const double dy = path_states_[i].y - current.y;
        const double d2 = dx*dx + dy*dy;
        if (d2 < d2_cl) { d2_cl = d2; i_cl = static_cast<int>(i); }
    }
    if (std::sqrt(d2_cl) > lookahead_capture_radius_) return false;

    ref_x.assign(N + 1, MpcController::State{});
    ref_u.assign(N,     MpcController::Control{});

    const double t_start = path_time_[i_cl];

    int i = i_cl;
    const int n = static_cast<int>(path_states_.size());

    for (int k = 0; k <= N; ++k) {
        const double t_q = t_start + k * dt;

        while (i < n - 1 && path_time_[i + 1] < t_q) ++i;

        if (i >= n - 1) {
            ref_x[k] = path_states_.back();
            ref_x[k].vx = 0.0;
            ref_x[k].vy = 0.0;
            ref_x[k].r = 0.0;
            if (k < N) { ref_u[k].a = 0.0; ref_u[k].delta = 0.0; }
            continue;
        }

        const double t0 = path_time_[i];
        const double t1 = path_time_[i + 1];
        const double dt_seg = std::max(1e-6, t1 - t0);
        const double alpha = std::clamp((t_q - t0) / dt_seg, 0.0, 1.0);

        const auto& s0 = path_states_[i];
        const auto& s1 = path_states_[i + 1];
        ref_x[k].x   = s0.x + alpha * (s1.x - s0.x);
        ref_x[k].y   = s0.y + alpha * (s1.y - s0.y);
        ref_x[k].yaw = s0.yaw + alpha * wrapAngle(s1.yaw - s0.yaw);
        ref_x[k].vx  = s0.vx + alpha * (s1.vx - s0.vx);
        ref_x[k].vy  = 0.0;
        ref_x[k].r   = s0.r + alpha * (s1.r - s0.r);

        if (k < N) {
            const size_t idx = std::min<size_t>(path_a_ref_.size() - 1, i);
            ref_u[k].a     = path_a_ref_[idx];
            ref_u[k].delta = path_delta_ref_[std::min<size_t>(path_delta_ref_.size() - 1, i)];
        }
    }
    return true;
}

void MpcNode::controlTick(const ros::TimerEvent&) {
    MpcController::State x0;
    bool odom_ready = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        x0 = current_state_;
        odom_ready = has_odom_;
    }

    if (!odom_ready) return;

    {
        std::lock_guard<std::mutex> lock(ref_mutex_);
        if (has_path_ && !goal_reached_) {
            const auto& goal = path_states_.back();
            const double dist = std::hypot(x0.x - goal.x, x0.y - goal.y);
            if (dist < goal_reach_radius_ && std::abs(x0.vx) < goal_reach_speed_)
                goal_reached_ = true;
        }
    }
    if (goal_reached_) {
        std_msgs::Float64MultiArray cmd;
        const double brake = (std::abs(x0.vx) > 0.05) ? -std::copysign(1.0, x0.vx) : 0.0;
        cmd.data = {brake, 0.0};
        cmd_pub_.publish(cmd);
        return;
    }

    std::vector<MpcController::State>   ref_x;
    std::vector<MpcController::Control> ref_u;
    bool ready = false;
    {
        std::lock_guard<std::mutex> lock(ref_mutex_);
        if (has_path_ && has_vel_ && has_steer_ && has_accel_ &&
            path_states_.size() >= 2) {
            ready = buildReferenceHorizon(x0, ref_x, ref_u);
        }
    }

    if (!ready) {
        std_msgs::Float64MultiArray cmd;
        cmd.data = {0.0, 0.0};
        cmd_pub_.publish(cmd);
        return;
    }

    auto result = mpc_->solve(x0, ref_x, ref_u);
    if (!result.success) {
        std_msgs::Float64MultiArray cmd;
        cmd.data = {0.0, 0.0};
        cmd_pub_.publish(cmd);
        return;
    }

    std_msgs::Float64MultiArray cmd;
    cmd.data = {result.u.a, result.u.delta};
    cmd_pub_.publish(cmd);

    nav_msgs::Path pred;
    pred.header.stamp = ros::Time::now();
    pred.header.frame_id = path_frame_id_.empty() ? "map" : path_frame_id_;
    pred.poses.reserve(result.predicted_x.size());
    for (const auto& s : result.predicted_x) {
        geometry_msgs::PoseStamped ps;
        ps.header = pred.header;
        ps.pose.position.x = s.x;
        ps.pose.position.y = s.y;
        ps.pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), s.yaw));
        pred.poses.push_back(ps);
    }
    predicted_pub_.publish(pred);

    const double dxw = x0.x - ref_x[0].x;
    const double dyw = x0.y - ref_x[0].y;
    const double e_lat = -std::sin(ref_x[0].yaw) * dxw + std::cos(ref_x[0].yaw) * dyw;
    const double e_yaw = wrapAngle(x0.yaw - ref_x[0].yaw);
    const double e_v   = x0.vx - ref_x[0].vx;
    std_msgs::Float64MultiArray err;
    err.data = {e_lat, e_yaw, e_v};
    error_pub_.publish(err);
}
