#ifndef HYBRID_ASTAR_CPP_MPC_NODE_HPP_
#define HYBRID_ASTAR_CPP_MPC_NODE_HPP_

#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Float64MultiArray.h>
#include <visualization_msgs/MarkerArray.h>

#include <mutex>
#include <memory>
#include <vector>

#include "hybrid_astar_cpp/mpc_controller.hpp"

// ROS1 wrapper around MpcController. Subscribes to astar_path,
// astar_velocity_profile, astar_steering, astar_acceleration and odom;
// publishes mpc_cmd [a, delta], mpc_predicted_path, mpc_tracking_error.
class MpcNode {
public:
    MpcNode(const ros::NodeHandle& nh, const ros::NodeHandle& private_nh);

private:
    // -- Callbacks ----------------------------------------------------------
    void pathCallback(const nav_msgs::PathConstPtr& msg);
    void velocityCallback(const std_msgs::Float64MultiArrayConstPtr& msg);
    void steeringCallback(const std_msgs::Float64MultiArrayConstPtr& msg);
    void accelerationCallback(const std_msgs::Float64MultiArrayConstPtr& msg);
    void odomCallback(const nav_msgs::OdometryConstPtr& msg);

    // -- Main control tick --------------------------------------------------
    void controlTick(const ros::TimerEvent& event);

    // -- Reference horizon construction ------------------------------------
    bool buildReferenceHorizon(
        const MpcController::State& current,
        std::vector<MpcController::State>&   ref_x,
        std::vector<MpcController::Control>& ref_u);

    void rebuildTimeAxis();
    void updateReferenceYawRates();
    void flushCachedMessages();

    // -- ROS I/O ------------------------------------------------------------
    ros::Subscriber path_sub_;
    ros::Subscriber vel_sub_, steer_sub_, accel_sub_;
    ros::Subscriber odom_sub_;

    ros::Publisher cmd_pub_;
    ros::Publisher predicted_pub_;
    ros::Publisher error_pub_;
    ros::Publisher reference_pub_;

    ros::Timer control_timer_;

    // -- Cached reference trajectory ---------------------------------------
    std::mutex ref_mutex_;
    std::vector<MpcController::State>   path_states_;
    std::vector<int>                    path_direction_sign_;
    std::vector<double>                 path_a_ref_;
    std::vector<double>                 path_delta_ref_;
    std::vector<double>                 path_time_;
    bool                                has_path_ = false;
    bool                                has_vel_  = false;
    bool                                has_steer_= false;
    bool                                has_accel_= false;
    std::string                         path_frame_id_;

    std::vector<double>                 raw_vel_cache_;
    std::vector<double>                 raw_steer_cache_;
    std::vector<double>                 raw_accel_cache_;

    // -- Vehicle state ------------------------------------------------------
    std::mutex state_mutex_;
    MpcController::State                current_state_;
    bool                                has_odom_ = false;

    // -- Controller --------------------------------------------------------
    std::unique_ptr<MpcController>      mpc_;
    double                              control_dt_ = 0.05;
    double                              lookahead_capture_radius_ = 25.0;
    double                              wheelbase_ = 2.7;

    // -- Goal-reached state ------------------------------------------------
    bool   goal_reached_       = false;
    double goal_reach_radius_  = 0.5;
    double goal_reach_speed_   = 0.3;
};

#endif  // HYBRID_ASTAR_CPP_MPC_NODE_HPP_
