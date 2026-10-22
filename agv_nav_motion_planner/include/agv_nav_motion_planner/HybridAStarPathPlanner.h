/**
 * @file HybridAStarPathPlanner.h
 * @brief Contains the HybridAStarPathPlanner class
 */

#ifndef HYBRIDASTARPATHPLANNER_H_
#define HYBRIDASTARPATHPLANNER_H_

#include "AStar.h"
#include "PathNode.h"
#include "World.h"
#include <boost/date_time/posix_time/posix_time.hpp>

/**
 * @class HybridAStarPathPlanner
 * Hybrid-A* style planner:
 * - graph search with kinematically feasible motion primitives
 * - weighted heuristic (f = g + w*h) for faster convergence
 * - bounded planning time with best-so-far fallback path
 */
class HybridAStarPathPlanner : public AStar {
private:
  World *w_;
  boost::posix_time::ptime startingTime_;
  int secondsToCalculatePath_;
  double heuristicWeight_;
  PathNode *bestNode_;
  double bestHeuristicValue_;

public:
  HybridAStarPathPlanner(PathNode *startNode, World *world,
                         boost::posix_time::ptime startTime, int timeAllowed,
                         double heuristicWeight);
  ~HybridAStarPathPlanner();

  std::vector<Node *> solve();

private:
  std::vector<Node *> clonePath(PathNode *endNode);
};

#endif /* HYBRIDASTARPATHPLANNER_H_ */
