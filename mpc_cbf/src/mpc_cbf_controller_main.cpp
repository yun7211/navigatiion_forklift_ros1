#include <csignal>
#include <exception>

#include "mpc_cbf/mpc_cbf_controller_node.hpp"

namespace
{
volatile std::sig_atomic_t stop_requested = 0;
void requestStop(int) { stop_requested = 1; }
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "mpc_cbf_controller_node");
  std::signal(SIGINT, requestStop);
  std::signal(SIGTERM, requestStop);
  int result = 0;
  try {
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");
    mpc_cbf::MpcCbfControllerNode node(nh, private_nh);
    ros::Rate rate(10);
    while (ros::ok() && !stop_requested) {
      ros::spinOnce();
      rate.sleep();
    }
    if (ros::ok()) node.stop();
  } catch (const std::exception& error) {
    ROS_ERROR("%s", error.what());
    result = 1;
  }
  return result;
}
