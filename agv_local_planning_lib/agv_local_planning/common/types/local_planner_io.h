#pragma once

#include <string>
#include <vector>

#include "agv_local_planning/common/macros.h"
#include "agv_local_planning/common/types/pose_point.h"
#include "agv_local_planning/common/types/local_trajectory_points.h"

AGV_LOCAL_PLANNING_LIB_NAMESPACE_BEGIN
using namespace AGV_LOCAL_PLANNING_LIB_COMMON_NAMESPACE;

struct LocalPlannerInput {
  PosePoint current_pose;
  PosePoint target_pose;
  std::vector<PosePoint> global_trajectory;
  std::vector<PosePoint> obstacles;
  double speed = 1.0;
};

struct LocalPlannerOutput {
  LocalTrajectory trajectory;
  bool success = false;
  std::string message;
};

AGV_LOCAL_PLANNING_LIB_NAMESPACE_END
