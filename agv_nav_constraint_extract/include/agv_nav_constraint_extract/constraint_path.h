#pragma once

#include <agv_nav_generic/types.h>
#include <agv_nav_generic/path_utils.h>

namespace constraint_extract {

  class ConstraintPath : public agv_nav_generic::PathInterface  {
  public:
    ConstraintPath(const agv_nav_generic::PathInterface &p);
    //! Computes a sumbsampled path.
    const agv_nav_generic::Path& extractPath(double minDist, double maxDist, double maxRotation);
    const agv_nav_generic::Path& getOrigPath() const { return orig_path; }
    const std::vector<unsigned int> getSubsampledIdx() const { return subsampled_idx; }
    bool addStep(const agv_nav_generic::Pose2d &p1, const agv_nav_generic::Pose2d &p2, double maxDist, double maxRotation) const;

  private:
    agv_nav_generic::Path orig_path;
    agv_nav_generic::Path path;
    std::vector<unsigned int> subsampled_idx;
  };
  
} // namespace
