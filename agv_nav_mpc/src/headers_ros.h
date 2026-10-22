#pragma once

#include "commonDefines.h"

// ROS headers are sloppy, disable some of the warnings for them.

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-pedantic"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wfloat-equal"

#include <ros/ros.h>
#include <ros/callback_queue.h>

#include <agv_nav_msgs/ControllerTrajectoryChunkVec.h>
#include <agv_nav_msgs/ControllerTrajectoryChunk.h>
#include <agv_nav_msgs/ControllerReport.h>
#include <agv_nav_msgs/ControllerCommand.h>
#include <agv_nav_msgs/ActiveRobots.h>

#include <geometry_msgs/Twist.h>

#include <gazebo_msgs/LinkState.h>
#include <gazebo_msgs/LinkStates.h>
#include <tf/transform_listener.h>

#pragma GCC diagnostic pop
