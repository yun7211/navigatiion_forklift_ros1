#pragma once

#include <agv_nav_msgs/RobotTarget.h>
#include <agv_nav_msgs/Path.h>
#include <agv_nav_geometry/geometry.h>
#include <agv_nav_geometry/pallet_model_2d.h>


// TODO fix this
inline agv_nav_geometry::PalletModel2dWithState getPalletModelFromRobotTarget(const agv_nav_msgs::RobotTarget &msg, bool start = false) {
    // Get the type of load - todo a factory - need to add some cleaning 
    agv_nav_geometry::PalletModel2dInterface* model = 0x0;
    agv_nav_geometry::PalletModel2dEUR EUR;
    agv_nav_geometry::PalletModel2dHalf half;
    unsigned int load = msg.goal_load.status;
    if (start)
      load = msg.current_load.status;
    switch (load) {
    case 1:
        model = &EUR;
        break;
    case 2:
        model = &half;
        break;
    default:
        ROS_WARN("Don't know what to LOAD/UNLOAD - will assume a EUR pallet for now.");
        model = &EUR;
        break;
    }
    
    agv_nav_geometry::PalletModel2dWithState pm(*model);
    
    // Move the load to the specified pick up location...
    if (start)
        pm.update(agv_nav_conversions::createPose2dFromMsg(msg.start.pose));
    else
        pm.update(agv_nav_conversions::createPose2dFromMsg(msg.goal.pose));
    return pm;
}
