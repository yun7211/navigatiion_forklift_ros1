/**
 * @file HybridAStarPathPlanner.cpp
 */

#include "agv_nav_motion_planner/HybridAStarPathPlanner.h"

#include <iostream>

HybridAStarPathPlanner::HybridAStarPathPlanner(PathNode *startNode, World *world,
                                               boost::posix_time::ptime startTime,
                                               int timeAllowed,
                                               double heuristicWeight)
    : AStar(startNode) {
  w_ = world;
  startingTime_ = startTime;
  secondsToCalculatePath_ = timeAllowed;
  heuristicWeight_ = heuristicWeight;
  bestNode_ = 0;
  bestHeuristicValue_ = INFINITY;

  std::vector<Configuration *> goalConfs;
  std::vector<Configuration *> startConfs = startNode->getConfigurations();
  for (std::vector<Configuration *>::iterator it = startConfs.begin();
       it != startConfs.end(); it++) {
    goalConfs.push_back((*it)->getMission()->getGoalConfiguration()->clone());
  }
  goalNode_ = new PathNode(goalConfs, w_, 0);
}

HybridAStarPathPlanner::~HybridAStarPathPlanner() {
}

std::vector<Node *> HybridAStarPathPlanner::solve() {
  std::vector<Node *> sol;

  // Hybrid-A* usually runs as weighted A* with bounded time.
  const double oldHeuristicWeight = WP::HEURISTIC_VALUE_MULTIPLIER;
  WP::setHeuristicValueMultiplier(heuristicWeight_);

  boost::posix_time::time_duration timeElapsed(
      boost::posix_time::microsec_clock::local_time() - startingTime_);

  while (true) {
    if (secondsToCalculatePath_ > 0 &&
        timeElapsed.total_seconds() >= secondsToCalculatePath_) {
      break;
    }

    if (this->openListSize() >= (int)WP::EXPANSION_QUEUE_MAX) {
      if (WP::LOG_LEVEL >= 1) {
        writeLogLine("Expansion queue space exhausted", "HybridAStarPathPlanner",
                     WP::LOG_FILE);
      }
      break;
    }

    PathNode *candidate = dynamic_cast<PathNode *>(this->extractNode());
    if (!candidate) {
      if (WP::LOG_LEVEL >= 1) {
        writeLogLine("No more nodes to expand", "HybridAStarPathPlanner",
                     WP::LOG_FILE);
      }
      break;
    }

    if (candidate->getG() >= WP::COST_CUTOFF) {
      if (WP::LOG_LEVEL >= 1) {
        writeLogLine("Cost cutoff reached. No more expansions",
                     "HybridAStarPathPlanner", WP::LOG_FILE);
      }
      break;
    }

    if (candidate->getH() < bestHeuristicValue_) {
      bestHeuristicValue_ = candidate->getH();
      bestNode_ = candidate;
    }

    if (WP::LOG_LEVEL >= 1) {
      w_->visualizeConfigurations(candidate->getConfigurations());
    }

    if (candidate->equalContent(goalNode_)) {
      sol = this->clonePath(candidate);
      WP::setHeuristicValueMultiplier(oldHeuristicWeight);
      return sol;
    }

    std::vector<Node *> children = candidate->generateChildren();
    for (std::vector<Node *>::iterator it = children.begin(); it != children.end();
         it++) {
      this->insertNewNodeForExpansion(*it);
    }

    timeElapsed =
        boost::posix_time::microsec_clock::local_time() - startingTime_;
  }

  if (bestNode_ != 0) {
    sol = this->clonePath(bestNode_);
  }

  WP::setHeuristicValueMultiplier(oldHeuristicWeight);
  return sol;
}

std::vector<Node *> HybridAStarPathPlanner::clonePath(PathNode *endNode) {
  std::vector<Node *> result;
  while (endNode) {
    result.push_back(endNode->clone());
    endNode = dynamic_cast<PathNode *>(endNode->getParent());
  }

  Node *parent;
  Node *son;
  std::vector<Node *>::iterator it = result.begin();
  son = (*it);
  it++;
  while (it != result.end()) {
    parent = (*it);
    son->setParent(parent);
    son = parent;
    it++;
  }

  std::vector<Node *> reversedResult;
  for (std::vector<Node *>::reverse_iterator rit = result.rbegin();
       rit != result.rend(); rit++) {
    reversedResult.push_back(*rit);
  }
  return reversedResult;
}
