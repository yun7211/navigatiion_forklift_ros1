#include "hybrid_astar_cpp/planner_node.hpp"
#include "hybrid_astar_cpp/curvature.hpp"
#include "hybrid_astar_cpp/reference_trajectory.hpp"

#include <std_msgs/Float64MultiArray.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <utility>

namespace {
double wrapAngle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

Pose2D pose2DFromPose(const geometry_msgs::Pose& pose) {
    return Pose2D{
        pose.position.x,
        pose.position.y,
        tf2::getYaw(pose.orientation),
    };
}

geometry_msgs::Pose poseFromPose2D(const Pose2D& pose2d) {
    geometry_msgs::Pose pose;
    pose.position.x = pose2d.x;
    pose.position.y = pose2d.y;
    pose.position.z = 0.0;
    pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), pose2d.yaw));
    return pose;
}

void appendPoseMarker(visualization_msgs::MarkerArray& marker_array,
                      const std_msgs::Header& header,
                      const geometry_msgs::Pose& pose,
                      int marker_id,
                      float r,
                      float g,
                      float b,
                      const std::string& label) {
    visualization_msgs::Marker arrow;
    arrow.header = header;
    arrow.ns = "planner_pose_arrows";
    arrow.id = marker_id;
    arrow.type = visualization_msgs::Marker::ARROW;
    arrow.action = visualization_msgs::Marker::ADD;
    arrow.pose = pose;
    arrow.pose.position.z = 0.12;
    arrow.scale.x = 0.55;
    arrow.scale.y = 0.10;
    arrow.scale.z = 0.10;
    arrow.color.r = r;
    arrow.color.g = g;
    arrow.color.b = b;
    arrow.color.a = 0.95;
    marker_array.markers.push_back(arrow);

    visualization_msgs::Marker text;
    text.header = header;
    text.ns = "planner_pose_labels";
    text.id = marker_id;
    text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::Marker::ADD;
    text.pose = pose;
    text.pose.position.z = 0.48;
    text.scale.z = 0.22;
    text.color.r = r;
    text.color.g = g;
    text.color.b = b;
    text.color.a = 0.95;
    text.text = label;
    marker_array.markers.push_back(text);
}

void appendDeleteMarker(visualization_msgs::MarkerArray& marker_array,
                        const std_msgs::Header& header,
                        const std::string& ns,
                        int marker_id) {
    visualization_msgs::Marker marker;
    marker.header = header;
    marker.ns = ns;
    marker.id = marker_id;
    marker.action = visualization_msgs::Marker::DELETE;
    marker_array.markers.push_back(marker);
}

double pathStepLength(const Pose2D& a, const Pose2D& b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

bool hasDirectionChangeInTail(const std::vector<Pose2D>& path, double tail_distance) {
    if (path.size() < 2 || tail_distance <= 0.0) {
        return false;
    }

    double accumulated_distance = 0.0;
    for (size_t i = path.size() - 1; i > 0; --i) {
        if (path[i].direction != path[i - 1].direction) {
            return true;
        }
        accumulated_distance += pathStepLength(path[i], path[i - 1]);
        if (accumulated_distance >= tail_distance) {
            break;
        }
    }
    return false;
}

bool isComfortablySafePose(const Pose2D& pose,
                           const std::shared_ptr<GridCollision>& strict_checker,
                           const std::shared_ptr<GridCollision>& clearance_checker,
                           double min_center_clearance) {
    if (!strict_checker || !clearance_checker) {
        return false;
    }

    if (!strict_checker->isCollisionFree(pose.x, pose.y, pose.yaw)) {
        return false;
    }

    return clearance_checker->getObstacleDistance(pose.x, pose.y) >= min_center_clearance;
}

bool findSafeGoalPose(const Pose2D& requested_goal,
                      const std::shared_ptr<GridCollision>& strict_checker,
                      const std::shared_ptr<GridCollision>& clearance_checker,
                      double max_pullback_distance,
                      double pullback_step,
                      double min_center_clearance,
                      Pose2D& safe_goal) {
    if (isComfortablySafePose(
            requested_goal, strict_checker, clearance_checker, min_center_clearance)) {
        safe_goal = requested_goal;
        return true;
    }

    if (max_pullback_distance <= 0.0 || pullback_step <= 0.0) {
        return false;
    }

    for (double distance = pullback_step;
         distance <= max_pullback_distance + 1e-6;
         distance += pullback_step) {
        Pose2D candidate = requested_goal;
        candidate.x -= distance * std::cos(requested_goal.yaw);
        candidate.y -= distance * std::sin(requested_goal.yaw);
        if (isComfortablySafePose(
                candidate, strict_checker, clearance_checker, min_center_clearance)) {
            safe_goal = candidate;
            return true;
        }
    }

    return false;
}

bool findSafeStartPose(const Pose2D& requested_start,
                       const std::shared_ptr<GridCollision>& strict_checker,
                       const std::shared_ptr<GridCollision>& clearance_checker,
                       double max_adjust_distance,
                       double adjust_step,
                       double min_center_clearance,
                       Pose2D& safe_start) {
    if (isComfortablySafePose(
            requested_start, strict_checker, clearance_checker, min_center_clearance)) {
        safe_start = requested_start;
        return true;
    }

    if (max_adjust_distance <= 0.0 || adjust_step <= 0.0) {
        return false;
    }

    bool found = false;
    double best_distance = std::numeric_limits<double>::infinity();
    Pose2D best_pose = requested_start;

    for (double distance = adjust_step;
         distance <= max_adjust_distance + 1e-6;
         distance += adjust_step) {
        for (double sign : {1.0, -1.0}) {
            Pose2D candidate = requested_start;
            candidate.x += sign * distance * std::cos(requested_start.yaw);
            candidate.y += sign * distance * std::sin(requested_start.yaw);
            if (!isComfortablySafePose(
                    candidate, strict_checker, clearance_checker, min_center_clearance)) {
                continue;
            }
            if (distance < best_distance) {
                best_distance = distance;
                best_pose = candidate;
                found = true;
            }
        }
    }

    if (found) {
        safe_start = best_pose;
    }
    return found;
}

Pose2D chooseSafeHandoffPose(const std::vector<Pose2D>& path,
                             const std::shared_ptr<GridCollision>& strict_checker,
                             const std::shared_ptr<GridCollision>& clearance_checker,
                             double tail_distance,
                             double min_backtrack_distance,
                             double min_center_clearance) {
    if (path.empty()) {
        return Pose2D{};
    }

    const bool tail_has_direction_change = hasDirectionChangeInTail(path, tail_distance);
    if (!tail_has_direction_change &&
        isComfortablySafePose(
            path.back(), strict_checker, clearance_checker, min_center_clearance)) {
        return path.back();
    }

    const double required_backtrack = tail_has_direction_change
        ? std::max(tail_distance, min_backtrack_distance)
        : min_backtrack_distance;

    double accumulated_distance = 0.0;
    for (int i = static_cast<int>(path.size()) - 1; i >= 0; --i) {
        if (i < static_cast<int>(path.size()) - 1) {
            accumulated_distance += pathStepLength(path[i], path[i + 1]);
        }

        if (accumulated_distance + 1e-6 < required_backtrack) {
            continue;
        }

        if (isComfortablySafePose(
                path[i], strict_checker, clearance_checker, min_center_clearance)) {
            return path[i];
        }
    }

    for (int i = static_cast<int>(path.size()) - 1; i >= 0; --i) {
        if (isComfortablySafePose(
                path[i], strict_checker, clearance_checker, min_center_clearance)) {
            return path[i];
        }
    }

    return path.back();
}
}  // namespace

PlannerNode::PlannerNode(const ros::NodeHandle& nh, const ros::NodeHandle& private_nh)
    : private_nh_(private_nh) {
    // 1. Read member parameters (planPath reads the rest on demand)
    private_nh_.param<std::string>("map_frame", map_frame_, "map");
    private_nh_.param("xy_resolution", xy_res_, 0.25);
    private_nh_.param("min_turning_radius", min_turning_radius_, 1.0);
    private_nh_.param("use_live_start_from_odom", use_live_start_from_odom_, false);
    private_nh_.param("odom_replan_min_translation", odom_replan_min_translation_, 0.20);
    private_nh_.param("odom_replan_min_yaw", odom_replan_min_yaw_, 0.18);
    private_nh_.param("odom_replan_min_interval_s", odom_replan_min_interval_s_, 0.6);
    odom_replan_min_translation_ = std::max(0.0, odom_replan_min_translation_);
    odom_replan_min_yaw_ = std::max(0.0, odom_replan_min_yaw_);
    odom_replan_min_interval_s_ = std::max(0.0, odom_replan_min_interval_s_);

    // 2. Setup Publishers
    path_pub_           = nh.advertise<nav_msgs::Path>("astar_path", 10);
    raw_path_pub_       = nh.advertise<nav_msgs::Path>("astar_path_raw", 10);
    velocity_pub_       = nh.advertise<std_msgs::Float64MultiArray>("astar_velocity_profile", 10);
    curvature_pub_      = nh.advertise<std_msgs::Float64MultiArray>("astar_curvature", 10);
    steering_avg_pub_   = nh.advertise<std_msgs::Float64MultiArray>("astar_steering", 10);
    steering_left_pub_  = nh.advertise<std_msgs::Float64MultiArray>("astar_steering_left", 10);
    steering_right_pub_ = nh.advertise<std_msgs::Float64MultiArray>("astar_steering_right", 10);
    acceleration_pub_   = nh.advertise<std_msgs::Float64MultiArray>("astar_acceleration", 10);
    reference_trajectory_pub_ =
        nh.advertise<std_msgs::Float64MultiArray>("astar_reference_trajectory", 10);
    footprint_pub_      = nh.advertise<visualization_msgs::MarkerArray>("astar_footprints", 10);

    // 3. Setup Subscribers
    grid_sub_ = nh.subscribe<nav_msgs::OccupancyGrid>(
        "astar_grid", 10, &PlannerNode::gridCallback, this);

    start_sub_ = nh.subscribe<geometry_msgs::PoseWithCovarianceStamped>(
        "/initialpose", 10, &PlannerNode::initialPoseCallback, this);

    if (use_live_start_from_odom_) {
        std::string odom_topic;
        private_nh_.param<std::string>("live_start_topic", odom_topic, "/odom");
        odom_sub_ = nh.subscribe<nav_msgs::Odometry>(
            odom_topic, 10, &PlannerNode::odomCallback, this);
    }

    goal_sub_ = nh.subscribe<geometry_msgs::PoseStamped>(
        "/goal_pose", 10, &PlannerNode::goalPoseCallback, this);

    ROS_INFO("C++ Hybrid A* Backend Initialized. Waiting for Grid, Start, and Goal...");
}

void PlannerNode::gridCallback(const nav_msgs::OccupancyGridConstPtr& msg) {
    bool should_replan = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_grid_ = *msg;
        has_grid_ = true;
        should_replan = has_start_ && has_goal_;
    }

    if (should_replan) {
        planPath();
    }
}

void PlannerNode::initialPoseCallback(const geometry_msgs::PoseWithCovarianceStampedConstPtr& msg) {
    bool should_replan = false;
    geometry_msgs::Pose start_pose_snapshot;
    std::string frame_id;
    int footprints_to_delete = 0;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        start_pose_ = msg->pose.pose;
        has_start_ = true;
        chain_from_last_goal_ = false;
        has_last_plan_end_ = false;
        has_goal_ = false;
        cached_dist_map_goal_x_ = std::numeric_limits<double>::quiet_NaN();
        cached_dist_map_goal_y_ = std::numeric_limits<double>::quiet_NaN();
        last_replan_start_pose_ = start_pose_;
        has_last_replan_start_ = true;
        last_replan_time_ = ros::Time::now();
        start_pose_snapshot = start_pose_;
        frame_id = current_grid_.header.frame_id.empty() ? map_frame_ : current_grid_.header.frame_id;
        footprints_to_delete = last_footprint_count_;
        last_footprint_count_ = 0;
        should_replan = false;
    }
    ROS_INFO("Start pose received.");
    publishResetVisualization(start_pose_snapshot, frame_id, footprints_to_delete);
    if (should_replan) {
        planPath();
    }
}

void PlannerNode::odomCallback(const nav_msgs::OdometryConstPtr& msg) {
    if (!use_live_start_from_odom_) {
        return;
    }

    bool should_replan = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        start_pose_ = msg->pose.pose;
        has_start_ = true;

        if (has_grid_ && has_goal_) {
            const ros::Time replan_stamp =
                (msg->header.stamp.sec == 0 && msg->header.stamp.nsec == 0)
                ? ros::Time::now()
                : msg->header.stamp;

            const double dx = start_pose_.position.x - last_replan_start_pose_.position.x;
            const double dy = start_pose_.position.y - last_replan_start_pose_.position.y;
            const double translation_delta = std::hypot(dx, dy);
            const double yaw_delta = std::abs(wrapAngle(
                tf2::getYaw(start_pose_.orientation) - tf2::getYaw(last_replan_start_pose_.orientation)));
            const double interval_delta = has_last_replan_start_
                ? (replan_stamp - last_replan_time_).toSec()
                : odom_replan_min_interval_s_;

            if (!has_last_replan_start_ || (
                interval_delta >= odom_replan_min_interval_s_ &&
                (translation_delta >= odom_replan_min_translation_ || yaw_delta >= odom_replan_min_yaw_))) {
                should_replan = true;
                last_replan_start_pose_ = start_pose_;
                has_last_replan_start_ = true;
                last_replan_time_ = replan_stamp;
            }
        }
    }

    if (should_replan) {
        planPath();
    }
}

void PlannerNode::goalPoseCallback(const geometry_msgs::PoseStampedConstPtr& msg) {
    bool should_replan = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!use_live_start_from_odom_ && chain_from_last_goal_ && has_goal_) {
            start_pose_ = goal_pose_;
            has_start_ = true;
            last_replan_start_pose_ = start_pose_;
            has_last_replan_start_ = true;
            last_replan_time_ = ros::Time::now();
            ROS_INFO("Chaining next plan from previous goal pose.");
        }
        goal_pose_ = msg->pose;
        has_goal_ = true;
        chain_from_last_goal_ = true;
        should_replan = has_grid_ && has_start_;
    }
    ROS_INFO("Goal pose received.");
    if (should_replan) {
        planPath();
    }
}

void PlannerNode::planPath() {
    nav_msgs::OccupancyGrid grid_snapshot;
    geometry_msgs::Pose start_pose_snapshot;
    geometry_msgs::Pose goal_pose_snapshot;

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!has_grid_ || !has_start_ || !has_goal_) {
            return;
        }
        grid_snapshot = current_grid_;
        start_pose_snapshot = start_pose_;
        goal_pose_snapshot = goal_pose_;
    }

    ROS_INFO("Starting C++ Hybrid A* planning...");
    auto start_time = std::chrono::high_resolution_clock::now();

    // 1. Read parameters (on demand, matching the ROS2 behavior)
    double c_len       = private_nh_.param("car_length", 0.9);
    double c_wid       = private_nh_.param("car_width", 0.45);
    double c_mar       = private_nh_.param("plan_margin", 0.04);
    double hard_obstacle_margin      = std::max(0.0, private_nh_.param("hard_obstacle_margin", 0.0));
    double footprint_display_margin  = std::max(0.0, private_nh_.param("footprint_display_margin", 0.0));
    double footprint_spacing         = std::max(0.05, private_nh_.param("footprint_spacing", 0.4));
    double planner_step_size         = std::max(0.05, private_nh_.param("planner_step_size", 0.2));
    int steer_samples                = std::max(3, private_nh_.param("steer_samples", 7));
    double planner_wheelbase         = std::max(0.05, private_nh_.param("planner_wheelbase", 0.5));
    double soft_obstacle_margin      = std::max(0.0, private_nh_.param("soft_obstacle_margin", 0.05));
    double obstacle_clearance_weight = std::max(0.0, private_nh_.param("obstacle_clearance_weight", 0.75));
    double clearance_relaxation_radius = std::max(0.0, private_nh_.param("clearance_relaxation_radius", 1.0));
    double terminal_safety_extra_margin = std::max(
        0.0, private_nh_.param("terminal_safety_extra_margin", 0.05));
    double terminal_goal_pullback_step = std::max(
        0.01, private_nh_.param("terminal_goal_pullback_step", 0.10));
    double terminal_goal_pullback_max_distance = std::max(
        0.0, private_nh_.param("terminal_goal_pullback_max_distance", 1.5));
    const double smoother_bspline_blend = std::clamp(
        private_nh_.param("smoother_bspline_blend", 0.65), 0.0, 1.0);
    const double smoother_max_point_shift = std::max(
        0.0, private_nh_.param("smoother_max_point_shift", 0.0));
    double smoother_goal_lock_distance = std::max(
        0.0, private_nh_.param("smoother_goal_lock_distance", 2.5));
    int smoother_cusp_guard_points = std::max(
        0, private_nh_.param("smoother_cusp_guard_points", 3));
    const double trajectory_resample_ds = std::max(
        0.01, private_nh_.param("trajectory_resample_ds", 0.05));
    const double curvature_resample_ds = std::max(
        0.01, private_nh_.param("curvature_resample_ds", 0.025));
    const int curvature_filter_window = std::max(
        1, private_nh_.param("curvature_filter_window", 9));
    const double curvature_rate_limit = std::max(
        0.0, private_nh_.param("curvature_rate_limit", 0.06));
    const double steering_rate_limit = std::max(
        0.0, private_nh_.param("steering_rate_limit", 0.35));
    const int acceleration_filter_window = std::max(
        1, private_nh_.param("acceleration_filter_window", 11));
    const double vel_jerk_max = std::max(
        0.01, private_nh_.param("vel_jerk_max", 1.2));
    double chain_start_min_backtrack = std::max(
        0.0, private_nh_.param("chain_start_min_backtrack", 1.0));
    double chain_start_clearance_padding = std::max(
        0.0, private_nh_.param("chain_start_clearance_padding", 0.05));
    min_turning_radius_ = std::max(0.05, private_nh_.param("min_turning_radius", 1.0));

    double planner_max_steer  = std::atan(planner_wheelbase / min_turning_radius_);
    double collision_margin   = c_mar + hard_obstacle_margin;
    double desired_clearance  = (c_wid * 0.5) + collision_margin + soft_obstacle_margin;

    // 2. Rebuild the collision checker and planner only when geometry params change.
    const bool rebuild = !collision_checker_ || !planner_ ||
        c_len                    != cached_c_len_            ||
        c_wid                    != cached_c_wid_            ||
        c_mar                    != cached_c_mar_            ||
        hard_obstacle_margin     != cached_hard_margin_      ||
        planner_step_size        != cached_step_size_        ||
        steer_samples            != cached_steer_samples_    ||
        planner_wheelbase        != cached_wheelbase_        ||
        soft_obstacle_margin     != cached_soft_margin_      ||
        obstacle_clearance_weight!= cached_clearance_weight_ ||
        clearance_relaxation_radius != cached_relax_radius_;

    if (rebuild) {
        collision_checker_ = std::make_shared<GridCollision>(72, c_len, c_wid, collision_margin);
        planner_ = std::make_unique<HybridAStar>(
            planner_step_size, planner_max_steer, steer_samples, planner_wheelbase, xy_res_, 72,
            desired_clearance, obstacle_clearance_weight, clearance_relaxation_radius);

        planner_->goal_pos_thresh       = private_nh_.param("goal_pos_thresh", 0.50);
        planner_->goal_yaw_thresh       = private_nh_.param("goal_yaw_thresh", 0.20);
        planner_->analytic_every_n      = private_nh_.param("analytic_every_n", 10);
        planner_->analytic_radius       = private_nh_.param("analytic_radius", 8.0);
        planner_->analytic_endpoint_tol = private_nh_.param("analytic_endpoint_tol", 0.50);
        planner_->final_snap_pos        = private_nh_.param("final_snap_pos", 0.35);
        planner_->final_snap_yaw        = private_nh_.param("final_snap_yaw", 0.35);
        planner_->detour_ratio          = private_nh_.param("detour_ratio", 3.0);
        planner_->penalty_reverse_      = std::max(0.0, private_nh_.param("penalty_reverse", 0.5));
        planner_->penalty_steer_        = std::max(0.0, private_nh_.param("penalty_steer", 0.005));
        planner_->penalty_steer_change_ = std::max(0.0, private_nh_.param("penalty_steer_change", 0.04));
        planner_->penalty_direction_change_ =
            std::max(0.0, private_nh_.param("penalty_direction_change", 0.5));

        cached_dist_map_goal_x_ = std::numeric_limits<double>::quiet_NaN();
        cached_dist_map_goal_y_ = std::numeric_limits<double>::quiet_NaN();

        cached_c_len_            = c_len;
        cached_c_wid_            = c_wid;
        cached_c_mar_            = c_mar;
        cached_hard_margin_      = hard_obstacle_margin;
        cached_step_size_        = planner_step_size;
        cached_steer_samples_    = steer_samples;
        cached_wheelbase_        = planner_wheelbase;
        cached_soft_margin_      = soft_obstacle_margin;
        cached_clearance_weight_ = obstacle_clearance_weight;
        cached_relax_radius_     = clearance_relaxation_radius;

        ROS_INFO("Rebuilt collision checker and planner.");
    }

    collision_checker_->updateGrid(grid_snapshot);

    std::shared_ptr<GridCollision> terminal_checker = collision_checker_;
    if (terminal_safety_extra_margin > 1e-6) {
        terminal_checker = std::make_shared<GridCollision>(
            72, c_len, c_wid, collision_margin + terminal_safety_extra_margin);
        terminal_checker->updateGrid(grid_snapshot);
    }

    // 3. Extract Poses
    const Pose2D requested_start_pose2d = pose2DFromPose(start_pose_snapshot);
    Pose2D planning_start_pose2d = requested_start_pose2d;
    geometry_msgs::Pose planning_start_pose_snapshot = start_pose_snapshot;
    const Pose2D requested_goal_pose2d = pose2DFromPose(goal_pose_snapshot);
    Pose2D planning_goal_pose2d = requested_goal_pose2d;
    geometry_msgs::Pose planning_goal_pose_snapshot = goal_pose_snapshot;
    const double terminal_center_clearance =
        (c_wid * 0.5) + collision_margin + terminal_safety_extra_margin +
        chain_start_clearance_padding;
    bool start_adjusted = false;
    const bool safe_start_found = findSafeStartPose(
        requested_start_pose2d,
        terminal_checker,
        collision_checker_,
        terminal_goal_pullback_max_distance,
        terminal_goal_pullback_step,
        terminal_center_clearance,
        planning_start_pose2d);
    if (!safe_start_found) {
        ROS_WARN(
            "Start pose is too tight or colliding. Move the estimate farther from obstacles "
            "or align it toward free space.");
    } else if (std::hypot(
                   planning_start_pose2d.x - requested_start_pose2d.x,
                   planning_start_pose2d.y - requested_start_pose2d.y) > 1e-3) {
        start_adjusted = true;
        planning_start_pose_snapshot = poseFromPose2D(planning_start_pose2d);
        ROS_WARN(
            "Requested start was too tight near obstacles. Planning from a safer start at "
            "(%.2f, %.2f, %.2f rad).",
            planning_start_pose2d.x,
            planning_start_pose2d.y,
            planning_start_pose2d.yaw);
    }
    bool goal_adjusted = false;
    const bool safe_goal_found = findSafeGoalPose(
        requested_goal_pose2d,
        terminal_checker,
        collision_checker_,
        terminal_goal_pullback_max_distance,
        terminal_goal_pullback_step,
        terminal_center_clearance,
        planning_goal_pose2d);
    if (!safe_goal_found) {
        ROS_WARN(
            "Goal pose is too tight for a safe terminal maneuver. Move it farther from obstacles "
            "or point it toward free space.");
    } else if (std::hypot(
                   planning_goal_pose2d.x - requested_goal_pose2d.x,
                   planning_goal_pose2d.y - requested_goal_pose2d.y) > 1e-3) {
        goal_adjusted = true;
        planning_goal_pose_snapshot = poseFromPose2D(planning_goal_pose2d);
        ROS_WARN(
            "Requested goal was too tight near obstacles. Planning to a safer pulled-back goal at "
            "(%.2f, %.2f, %.2f rad).",
            planning_goal_pose2d.x,
            planning_goal_pose2d.y,
            planning_goal_pose2d.yaw);
    }

    if (safe_goal_found) {
        const double goal_delta = std::hypot(
            planning_goal_pose2d.x - cached_dist_map_goal_x_,
            planning_goal_pose2d.y - cached_dist_map_goal_y_);
        if (!std::isfinite(cached_dist_map_goal_x_) || goal_delta > xy_res_ * 0.5) {
            collision_checker_->computeDistanceMap(planning_goal_pose2d.x, planning_goal_pose2d.y);
            cached_dist_map_goal_x_ = planning_goal_pose2d.x;
            cached_dist_map_goal_y_ = planning_goal_pose2d.y;
        }
    }

    // 4. Run the Search
    std::vector<Pose2D> final_path;
    bool success = false;
    if (safe_start_found && safe_goal_found) {
        success = planner_->plan(
            planning_start_pose2d,
            planning_goal_pose2d,
            collision_checker_,
            terminal_checker,
            final_path);
    }

    // 5. Publish raw path
    if (success && !final_path.empty()) {
        const std::string fid = grid_snapshot.header.frame_id.empty()
                                ? map_frame_ : grid_snapshot.header.frame_id;
        nav_msgs::Path raw_msg;
        raw_msg.header.stamp    = ros::Time::now();
        raw_msg.header.frame_id = fid;
        for (const auto& p : final_path) {
            geometry_msgs::PoseStamped ps;
            ps.header = raw_msg.header;
            ps.pose.position.x = p.x;
            ps.pose.position.y = p.y;
            ps.pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), p.yaw));
            raw_msg.poses.push_back(ps);
        }
        raw_path_pub_.publish(raw_msg);
    }

    // 5b. Smooth + resample
    if (success && !final_path.empty()) {
        PathSmoother smoother(smoother_goal_lock_distance, smoother_cusp_guard_points);
        smoother.smoothPath(
            final_path,
            collision_checker_,
            smoother_bspline_blend,
            smoother_max_point_shift);

        std::vector<Pose2D> resampled_path =
            PathCurvature::resampleUniformArcLength(final_path, trajectory_resample_ds);
        if (!resampled_path.empty()) {
            final_path = std::move(resampled_path);
        }
    }

    // 6. Velocity profile
    if (success && !final_path.empty()) {
        VelocityProfiler::Params vp;
        vp.v_max         = std::max(0.01, private_nh_.param("vel_max", 1.5));
        vp.v_max_reverse = std::max(0.01, private_nh_.param("vel_max_reverse", 0.5));
        vp.a_max         = std::max(0.01, private_nh_.param("vel_accel_max", 1.0));
        vp.d_max         = std::max(0.01, private_nh_.param("vel_decel_max", 1.5));
        vp.j_max         = vel_jerk_max;
        vp.a_lat_max     = std::max(0.01, private_nh_.param("vel_lat_accel_max", 1.5));
        vp.v_min_curv    = std::max(0.01, private_nh_.param("vel_min_curv", 0.1));
        VelocityProfiler::compute(
            final_path,
            vp,
            1e-4,
            curvature_resample_ds,
            curvature_filter_window,
            curvature_rate_limit);
    }

    // 7. Inverse kinematics
    const double car_track_width = std::max(0.01, private_nh_.param("car_track_width", 0.38));
    std::vector<WaypointKinematics> ik_result;
    if (success && !final_path.empty()) {
        ik_result = InverseKinematics::compute(
            final_path,
            planner_wheelbase,
            car_track_width,
            curvature_resample_ds,
            curvature_filter_window,
            curvature_rate_limit,
            steering_rate_limit,
            acceleration_filter_window,
            vel_jerk_max);
    }

    // 8. Reference trajectory
    std::vector<ReferenceTrajectory::Point> reference_trajectory;
    if (success && !final_path.empty()) {
        reference_trajectory = ReferenceTrajectory::assemble(final_path, ik_result);
    }

    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

    // 9. Construct messages
    const std::string frame_id = grid_snapshot.header.frame_id.empty() ? map_frame_ : grid_snapshot.header.frame_id;
    nav_msgs::Path path_msg;
    path_msg.header.stamp = ros::Time::now();
    path_msg.header.frame_id = frame_id;

    visualization_msgs::MarkerArray marker_array;
    appendPoseMarker(marker_array, path_msg.header, start_pose_snapshot, 1000, 0.10f, 0.82f, 1.0f, "START");
    if (start_adjusted) {
        appendPoseMarker(
            marker_array, path_msg.header, planning_start_pose_snapshot, 1003, 1.0f, 0.65f, 0.10f, "SAFE START");
    } else {
        appendDeleteMarker(marker_array, path_msg.header, "planner_pose_arrows", 1003);
        appendDeleteMarker(marker_array, path_msg.header, "planner_pose_labels", 1003);
    }
    appendPoseMarker(marker_array, path_msg.header, goal_pose_snapshot, 1001, 0.12f, 1.0f, 0.45f, "GOAL");
    if (goal_adjusted) {
        appendPoseMarker(
            marker_array, path_msg.header, planning_goal_pose_snapshot, 1002, 1.0f, 0.65f, 0.10f, "SAFE GOAL");
    } else {
        appendDeleteMarker(marker_array, path_msg.header, "planner_pose_arrows", 1002);
        appendDeleteMarker(marker_array, path_msg.header, "planner_pose_labels", 1002);
    }

    if (success && !final_path.empty()) {
        ROS_INFO("Path found! Length: %zu nodes. Time: %ld ms", final_path.size(), duration.count());

        int id_counter = 0;
        double distance_since_last_footprint = 0.0;
        for (size_t i = 0; i < final_path.size(); ++i) {
            geometry_msgs::PoseStamped ps;
            ps.header = path_msg.header;
            ps.pose.position.x = final_path[i].x;
            ps.pose.position.y = final_path[i].y;
            ps.pose.position.z = 0.0;

            ps.pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), final_path[i].yaw));
            path_msg.poses.push_back(ps);

            if (i > 0) {
                distance_since_last_footprint += std::hypot(
                    final_path[i].x - final_path[i - 1].x,
                    final_path[i].y - final_path[i - 1].y);
            }

            const bool is_last_pose = (i == final_path.size() - 1);
            const bool should_publish_footprint =
                (i == 0) || (distance_since_last_footprint >= footprint_spacing) || is_last_pose;

            if (should_publish_footprint) {
                visualization_msgs::Marker m;
                m.header = path_msg.header;
                m.ns = "car_footprints";
                m.id = id_counter++;
                m.type = visualization_msgs::Marker::CUBE;
                m.action = visualization_msgs::Marker::ADD;
                m.pose = ps.pose;
                m.pose.position.z = 0.05;
                m.scale.x = c_len + 2.0 * footprint_display_margin;
                m.scale.y = c_wid + 2.0 * footprint_display_margin;
                m.scale.z = 0.05;

                bool is_reversing = (final_path[i].direction < 0);
                if (is_reversing) {
                    m.color.r = 1.0; m.color.g = 0.35; m.color.b = 0.2; m.color.a = 0.40;
                } else {
                    m.color.r = 0.1; m.color.g = 0.7; m.color.b = 1.0; m.color.a = 0.30;
                }
                marker_array.markers.push_back(m);
                distance_since_last_footprint = 0.0;
            }
        }

        for (int j = id_counter; j < last_footprint_count_; ++j) {
            visualization_msgs::Marker m_del;
            m_del.header = path_msg.header;
            m_del.ns = "car_footprints";
            m_del.id = j;
            m_del.action = visualization_msgs::Marker::DELETE;
            marker_array.markers.push_back(m_del);
        }
        last_footprint_count_ = id_counter;

        const Pose2D handoff_pose2d = chooseSafeHandoffPose(
            final_path,
            terminal_checker,
            collision_checker_,
            smoother_goal_lock_distance,
            chain_start_min_backtrack,
            terminal_center_clearance);
        const geometry_msgs::Pose next_start_pose = poseFromPose2D(handoff_pose2d);

        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            last_plan_end_pose_ = next_start_pose;
            has_last_plan_end_ = true;
        }
    } else {
        ROS_WARN("Planner failed to find a valid path. Time: %ld ms", duration.count());
        for (int j = 0; j < last_footprint_count_; ++j) {
            visualization_msgs::Marker m_del;
            m_del.header = path_msg.header;
            m_del.ns = "car_footprints";
            m_del.id = j;
            m_del.action = visualization_msgs::Marker::DELETE;
            marker_array.markers.push_back(m_del);
        }
        last_footprint_count_ = 0;
    }

    // Publish geometry before the aligned arrays
    path_pub_.publish(path_msg);

    // Publish velocity profile
    std_msgs::Float64MultiArray vel_msg;
    vel_msg.data.reserve(final_path.size());
    for (const auto& pose : final_path) {
        vel_msg.data.push_back(pose.velocity);
    }
    velocity_pub_.publish(vel_msg);

    // Publish inverse kinematics
    std_msgs::Float64MultiArray curv_msg, steer_avg_msg, steer_left_msg, steer_right_msg, accel_msg;
    curv_msg.data.reserve(ik_result.size());
    steer_avg_msg.data.reserve(ik_result.size());
    steer_left_msg.data.reserve(ik_result.size());
    steer_right_msg.data.reserve(ik_result.size());
    accel_msg.data.reserve(ik_result.size());
    for (const auto& wk : ik_result) {
        curv_msg.data.push_back(wk.curvature);
        steer_avg_msg.data.push_back(wk.delta_avg);
        steer_left_msg.data.push_back(wk.delta_left);
        steer_right_msg.data.push_back(wk.delta_right);
        accel_msg.data.push_back(wk.acceleration);
    }
    curvature_pub_.publish(curv_msg);
    steering_avg_pub_.publish(steer_avg_msg);
    steering_left_pub_.publish(steer_left_msg);
    steering_right_pub_.publish(steer_right_msg);
    acceleration_pub_.publish(accel_msg);

    reference_trajectory_pub_.publish(
        ReferenceTrajectory::toMessage(reference_trajectory));

    footprint_pub_.publish(marker_array);
}

void PlannerNode::publishResetVisualization(
    const geometry_msgs::Pose& start_pose,
    const std::string& frame_id,
    int footprints_to_delete) {
    nav_msgs::Path path_msg;
    path_msg.header.stamp = ros::Time::now();
    path_msg.header.frame_id = frame_id.empty() ? map_frame_ : frame_id;
    path_pub_.publish(path_msg);
    reference_trajectory_pub_.publish(ReferenceTrajectory::toMessage({}));

    visualization_msgs::MarkerArray marker_array;
    appendPoseMarker(marker_array, path_msg.header, start_pose, 1000, 0.10f, 0.82f, 1.0f, "START");
    appendDeleteMarker(marker_array, path_msg.header, "planner_pose_arrows", 1003);
    appendDeleteMarker(marker_array, path_msg.header, "planner_pose_labels", 1003);
    appendDeleteMarker(marker_array, path_msg.header, "planner_pose_arrows", 1001);
    appendDeleteMarker(marker_array, path_msg.header, "planner_pose_labels", 1001);
    appendDeleteMarker(marker_array, path_msg.header, "planner_pose_arrows", 1002);
    appendDeleteMarker(marker_array, path_msg.header, "planner_pose_labels", 1002);

    for (int j = 0; j < footprints_to_delete; ++j) {
        appendDeleteMarker(marker_array, path_msg.header, "car_footprints", j);
    }

    footprint_pub_.publish(marker_array);
}
