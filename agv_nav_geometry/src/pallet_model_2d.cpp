#include <agv_nav_geometry/pallet_model_2d.h>
#include <agv_nav_generic/path_utils.h>

using namespace agv_nav_geometry;

PalletModel2dWithState::PalletModel2dWithState(const PalletModel2dInterface &m) {
  
  const Polygon& poly = m.getBoundingRegion();
  posePolygon_orig = Polygon(poly); // Overwrite the poly with the current model configuration...
  pickupPoses_orig = m.getPickupPoses();
  pickupPosesClose_orig = m.getPickupPosesClose();
  pickupPoseOffset_orig = m.getPickupPoseOffset();
  
}

void
PalletModel2dWithState::update(const agv_nav_generic::Pose2d &p)
{
  posePolygon = posePolygon_orig;
  movePoint2dContainer(posePolygon, p); // ... and move it to the right pose.

  pickupPoses = pickupPoses_orig;
  agv_nav_generic::moveToOrigin(pickupPoses, p);

  pickupPosesClose = pickupPosesClose_orig;
  agv_nav_generic::moveToOrigin(pickupPosesClose, p);

  agv_nav_generic::Pose2d offset = pickupPoseOffset_orig;
  pickupPoseOffset = agv_nav_generic::addPose2d(p, offset);
}

