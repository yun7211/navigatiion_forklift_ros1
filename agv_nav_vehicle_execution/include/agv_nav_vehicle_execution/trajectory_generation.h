#pragma once

#include <agv_nav_trajectory_processor/trajectory_processor_naive_ct.h>


// No previous trajectory.
std::pair<unsigned int, agv_nav_generic::TrajectoryChunks> computeTrajectoryChunksCASE3(const VehicleState &vs, const TrajectoryProcessor::Params &params, bool useCts) {
  
  agv_nav_generic::Path path = vs.getPath();
  
  TrajectoryProcessorNaiveCT gen;
  gen.addPathInterface(path);
  if (useCts) {
    agv_nav_generic::CoordinatedTimes cts = vs.getCoordinatedTimes();
    gen.addCoordinatedTimes(cts);
  }
  gen.setParams(params);
  agv_nav_generic::Trajectory traj = gen.getTrajectory();
  gen.printDebug();
  std::pair<unsigned int, agv_nav_generic::TrajectoryChunks> ret;
  ret.first = 0;
  ret.second = splitToTrajectoryChunks(traj, 10);
  
  return ret;
}
    

// Vehicle stopped and trajectory not completed (recover after a break)
std::pair<unsigned int, agv_nav_generic::TrajectoryChunks> computeTrajectoryChunksCASE1(VehicleState &vs, const TrajectoryProcessor::Params &params, unsigned int &pathIdx, bool useCts) {

  std::pair<unsigned int, agv_nav_generic::TrajectoryChunks> ret;
  agv_nav_generic::Path path = vs.getPath();

  // Cannot assume that the path is exactly the same as previous.
  // 1), need to find the path index to fit the current pose
  // 2), add the current pose as the first pose in the path
  // 3), we're really only into the trajectory -> simply truncate the path.
  // 4), recompute the trajectory.
  {
    agv_nav_generic::State2d state2d = vs.getCurrentState2d();
    std::vector<std::pair<size_t, double> > res = agv_nav_generic::findClosestStatesVec(path, state2d); 
    // Check that the path is in the right direction (maybe the second closest is better).
    assert(res.size() > 2);
    
    size_t max_nb_checks = 2;
    size_t iter = 0;
    while (iter < max_nb_checks) {
      if (checkDirection(state2d, path, res[iter].first)) {
        break;
      }
      iter++;
    }
    if (iter == max_nb_checks)
      iter = 0;
    pathIdx = res[iter].first;

    // Great - simply add the state2d to the path and generate the trajectory.
    path.setState2d(state2d, res[iter].first);

    // TODO - need to update and add CT.
    
    if (useCts) {
      agv_nav_generic::CoordinatedTimes cts = agv_nav_generic::truncateCts(vs.getCoordinatedTimes(), res[iter].first);
      vs.setCoordinatedTimes(cts);
    }
    
    path = truncatePath(path, res[iter].first);
  }

  // Check that the path is still valid...
  if (path.sizePath() < 3) {
    return ret;
  }
  TrajectoryProcessorNaiveCT gen;
  gen.addPathInterface(path);
  gen.setParams(params);
  agv_nav_generic::Trajectory traj = gen.getTrajectory();

  ret.first = 0;
  ret.second = splitToTrajectoryChunks(traj, 10);
  
  return ret;
}

// Vehicle is driving.
std::pair<unsigned int, agv_nav_generic::TrajectoryChunks> computeTrajectoryChunksCASE2(const VehicleState &vs, const TrajectoryProcessor::Params &params, const unsigned int &chunkIdx, unsigned int &pathIdx, double &pathChunkDistance, bool &valid, bool useCts) {

  valid = true;
  agv_nav_generic::Path path = vs.getPath();
  agv_nav_generic::CoordinatedTimes cts;
  if (useCts) {
    cts = vs.getCoordinatedTimes();
  }

  const agv_nav_generic::TrajectoryChunks& current_chunks = vs.getTrajectoryChunksRef();

  std::cout << "chunkIdx : " << chunkIdx << std::endl;
  std::cout << "current_chunks.size() : " << current_chunks.size() << std::endl;

  // 1), need to find the path index to fit the chunk_idx
  // 2), add the current pose as the first pose in the path
  // 3), we're really only into the trajectory -> simply truncate the path.
  // 4), recompute the trajectory.
  {
    agv_nav_generic::State2d state2d(current_chunks.getChunk(chunkIdx), 0);
    std::vector<std::pair<size_t, double> > res = agv_nav_generic::findClosestStatesVec(path, state2d); 
    // Check that the path is in the right direction (maybe the second closest is better).
    assert(res.size() > 2);
    
    size_t max_nb_checks = 2;
    size_t iter = 0;
    while (iter < max_nb_checks) {
      if (checkDirection(state2d, path, res[iter].first)) {
        break;
      }
      iter++;
    }
    if (iter == max_nb_checks)
      iter = 0;
    pathIdx = res[iter].first;
    pathChunkDistance = res[iter].second;
    
    // TODO add a sanity check here.
    // Need atleast the path to contain 2 points to continue from here... (this needs to be indenpentent on the chunk idx which due to slow speed could have much higher density)
    ROS_INFO_STREAM("pathIdx : " << pathIdx << " (" << path.sizePath() << ")");
    if ((pathIdx+3)> path.sizePath()) {
      valid = false;
      ROS_WARN_STREAM("To close to the end (not enough path points left in the path(!))");
      // return something empty...
      return std::pair<unsigned int, agv_nav_generic::TrajectoryChunks>();
    }
    ROS_INFO_STREAM("pathChunkDistance : " << pathChunkDistance);
    
    // CTS flipover check, this means that we have got a path index that is past the cts. 
    // Set back the path idx by keeping the cts and path point as second point, the current state2d will be set as the first entry below.
    if (!cts.empty()) {
      if (pathIdx > 1 && pathIdx < cts.size()-3) {
	if (cts[pathIdx] > 0.) {
	  ROS_ERROR_STREAM("================ CTS flipover check ==============");
	  pathIdx = pathIdx -1;
	}
      }
    }

    // Great - simply add the state2d to the path and generate the trajectory.
    path.setState2d(state2d, pathIdx);

    path = truncatePath(path, pathIdx);
    // need to update and add CT.
    if (!cts.empty()) {
      ROS_INFO_STREAM("BEFORE TRUNC cts.size() : " << cts.size());
      cts = truncateCts(cts, pathIdx);
      ROS_INFO_STREAM("AFTER TRUNC cts.size() : " << cts.size());
    }
    
    agv_nav_generic::makeValidPathCoordinatedTimesForTrajectoryProcessing(path,cts);
    ROS_INFO_STREAM("AFTER VALID cts.size() : " << cts.size());
  }

  TrajectoryProcessorNaiveCT gen;
  gen.addPathInterface(path);

  //gen.setStartIdxTime(ros::Time::now().toSec() + 0.5); // cts[0]
  // cts[0] -> the time to reach the chunkIdx.
  
  if (!cts.empty()) {
    cts[0] = vs.timeWhenChunkIdxIsReached(chunkIdx);
    ROS_INFO_STREAM("Time to reach chunkIdx " << chunkIdx << " : " << cts[0]);
    if (cts[0] < 0.) {
      ROS_ERROR("Invalid time to reach chunk.");
    }
  }
  gen.addCoordinatedTimes(cts);

  TrajectoryProcessor::Params params_local = params;
  params_local.debug = true; // Will generate a set of gnuplot files if enabled, check the gnuplot folder.
  params_local.debugPrefix = std::string("trajgen_CASE2/");
  gen.setParams(params_local);
  {
    agv_nav_generic::Control c;
    c.v = current_chunks.getChunk(chunkIdx).getDriveVel(0);
    c.w = current_chunks.getChunk(chunkIdx).getSteeringVel(0);
    gen.addControlConstraintPointAsStart(0, c);
  }

  gen.printDebug();
  agv_nav_generic::Trajectory traj = gen.getTrajectory();

  std::pair<unsigned int, agv_nav_generic::TrajectoryChunks> ret;
  ret.first = chunkIdx;
  ret.second = splitToTrajectoryChunks(traj, 10);
  
  return ret;
}

double getTargetStartGoalDistance(const agv_nav_msgs::RobotTarget &target) {
  agv_nav_generic::State2d start = agv_nav_conversions::createState2dFromPoseSteeringMsg(target.start);
  agv_nav_generic::State2d goal = agv_nav_conversions::createState2dFromPoseSteeringMsg(target.goal);
  return agv_nav_generic::getDistBetween(start.getPose2d(), goal.getPose2d());
}

bool getRepositioningPathUsingDrivenPath(agv_nav_generic::Path &path, const agv_nav_generic::PathInterface &drivenPath, double repositioningDistance) {
  
  if (drivenPath.sizePath() == 0)
    return false;
  
  double used_dist;
  path = agv_nav_generic::getRepositioningPath(drivenPath, repositioningDistance, used_dist);
  
  if (path.sizePath() == 0) {
    ROS_WARN("PathPlannerMRNode: Failed to find reposition path");
    return false;
  }
  return true;
}

bool getRepositioningPathMsgUsingDrivenPath(agv_nav_msgs::Path &path, const agv_nav_msgs::RobotTarget &target, const agv_nav_generic::PathInterface &drivenPath, double repositioningDistance) {
  agv_nav_generic::Path p;
  if (!getRepositioningPathUsingDrivenPath(p, drivenPath, repositioningDistance)) {
    return false;
  }
  path = agv_nav_conversions::createPathMsgFromPathInterface(p);
  path.target_start = target.start;
  path.target_goal = target.goal;
  return true;
}

