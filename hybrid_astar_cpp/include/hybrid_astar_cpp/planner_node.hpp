#ifndef HYBRID_ASTAR_CPP_PLANNER_NODE_HPP_
#define HYBRID_ASTAR_CPP_PLANNER_NODE_HPP_

#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <std_msgs/Float64MultiArray.h>
#include <visualization_msgs/MarkerArray.h>
#include <mutex>
#include <string>
#include <memory>
#include <limits>
#include "hybrid_astar_cpp/grid_collision.hpp"
#include "hybrid_astar_cpp/hybrid_astar.hpp"
#include "hybrid_astar_cpp/smoother.hpp"
#include "hybrid_astar_cpp/velocity_profile.hpp"
#include "hybrid_astar_cpp/inverse_kinematics.hpp"

class PlannerNode {
public:
    PlannerNode(const ros::NodeHandle& nh, const ros::NodeHandle& private_nh);

private:
    void gridCallback(const nav_msgs::OccupancyGridConstPtr& msg);
    void initialPoseCallback(const geometry_msgs::PoseWithCovarianceStampedConstPtr& msg);
    void odomCallback(const nav_msgs::OdometryConstPtr& msg);
    void goalPoseCallback(const geometry_msgs::PoseStampedConstPtr& msg);
    void planPath();
    void publishResetVisualization(
        const geometry_msgs::Pose& start_pose,
        const std::string& frame_id,
        int footprints_to_delete);

    ros::NodeHandle private_nh_;

    ros::Subscriber grid_sub_;
    ros::Subscriber start_sub_;
    ros::Subscriber odom_sub_;
    ros::Subscriber goal_sub_;
    ros::Publisher path_pub_;
    ros::Publisher raw_path_pub_;
    ros::Publisher velocity_pub_;
    ros::Publisher curvature_pub_;
    ros::Publisher steering_avg_pub_;
    ros::Publisher steering_left_pub_;
    ros::Publisher steering_right_pub_;
    ros::Publisher acceleration_pub_;
    ros::Publisher reference_trajectory_pub_;
    ros::Publisher footprint_pub_;

    std::mutex state_mutex_;
    nav_msgs::OccupancyGrid current_grid_;
    geometry_msgs::Pose start_pose_;
    geometry_msgs::Pose goal_pose_;
    geometry_msgs::Pose last_plan_end_pose_;
    geometry_msgs::Pose last_replan_start_pose_;
    bool has_grid_ = false;
    bool has_start_ = false;
    bool has_goal_ = false;
    bool chain_from_last_goal_ = false;
    bool has_last_plan_end_ = false;
    bool use_live_start_from_odom_ = false;
    bool has_last_replan_start_ = false;
    double odom_replan_min_translation_ = 0.0;
    double odom_replan_min_yaw_ = 0.0;
    double odom_replan_min_interval_s_ = 0.0;
    ros::Time last_replan_time_;

    double xy_res_;
    double min_turning_radius_;
    std::string map_frame_;

    // -----------------------------------------------------------------------
    // Cached planning objects (rebuilt only when parameters change)
    // -----------------------------------------------------------------------
    std::shared_ptr<GridCollision> collision_checker_;
    std::unique_ptr<HybridAStar>   planner_;

    // Parameter snapshot used to detect changes that require a rebuild
    double cached_c_len_           = -1.0;
    double cached_c_wid_           = -1.0;
    double cached_c_mar_           = -1.0;
    double cached_hard_margin_     = -1.0;
    double cached_step_size_       = -1.0;
    int    cached_steer_samples_   = -1;
    double cached_wheelbase_       = -1.0;
    double cached_soft_margin_     = -1.0;
    double cached_clearance_weight_= -1.0;
    double cached_relax_radius_    = -1.0;

    // Goal position for which the heuristic distance map was last computed
    double cached_dist_map_goal_x_ = std::numeric_limits<double>::quiet_NaN();
    double cached_dist_map_goal_y_ = std::numeric_limits<double>::quiet_NaN();

    // Number of footprint markers published in the last plan
    int last_footprint_count_ = 0;
};

#endif // HYBRID_ASTAR_CPP_PLANNER_NODE_HPP_
