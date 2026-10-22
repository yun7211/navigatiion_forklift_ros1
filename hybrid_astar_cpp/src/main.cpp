#include <memory>
#include <ros/ros.h>
#include "hybrid_astar_cpp/planner_node.hpp"

int main(int argc, char **argv) {
    ros::init(argc, argv, "hybrid_astar_cpp_node");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");
    PlannerNode node(nh, private_nh);
    ros::spin();
    return 0;
}
