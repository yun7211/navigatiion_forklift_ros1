#include "hybrid_astar_cpp/mpc_node.hpp"

int main(int argc, char** argv) {
    ros::init(argc, argv, "mpc_controller_node");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");
    MpcNode node(nh, private_nh);
    ros::spin();
    return 0;
}
