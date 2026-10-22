#pragma once

#include <agv_nav_constraint_extract/constraints.h>
#include <agv_nav_generic/subsample_path.h>
#include <agv_nav_geometry/robot_model_2d.h>

namespace constraint_extract {


//! Provides a method to extract contraint only relying on the provided path and the model - ant NOT any map. The provided path is instead assumed to be collision free.
class ConstraintExtractorModelOnly : public ConstraintExtractorInterface {
 public:
  class Params {
  public:
    Params() { 
      minDist = 0.1; 
      maxDist = 0.2; 
      maxRotation = 0.7; 
      forceOuterConvex = false;
      forceConstraintsPerPathPoint = false; // Currently needed in the scheduling?
      innerOffset = agv_nav_generic::Pose2d(0.1, 0.1, 0.1);
      forceParkingPolygons = true;
    }

    double minDist;
    double maxDist;
    double maxRotation;
    bool forceOuterConvex;
    bool forceConstraintsPerPathPoint;
    agv_nav_generic::Pose2d innerOffset;
    bool forceParkingPolygons;
  };

  ConstraintExtractorModelOnly(const agv_nav_generic::PathInterface &p, const agv_nav_geometry::RobotModel2dInterface &m, agv_nav_generic::RobotInternalState2d::LoadType loadType);
  
  void compute();

  const std::vector<size_t>& getSubSampledIdx() const;
  const agv_nav_geometry::Polygons& getOuterConstraints() const;
  const agv_nav_geometry::Polygons& getInnerConstraints() const;
  
  Params params;
  agv_nav_geometry::Polygons outerConstraints;
  agv_nav_geometry::Polygons innerConstraints;
  std::vector<size_t> sub_idx;
  
  const agv_nav_generic::PathInterface &path;
  const agv_nav_geometry::RobotModel2dInterface &model;
  
  private:
  agv_nav_geometry::Polygons upSample(const agv_nav_geometry::Polygons &polygons, const std::vector<size_t>& subsample_idx);
  
  bool computed_;
  agv_nav_generic::RobotInternalState2d::LoadType loadType_;
};
  
} // namespace
