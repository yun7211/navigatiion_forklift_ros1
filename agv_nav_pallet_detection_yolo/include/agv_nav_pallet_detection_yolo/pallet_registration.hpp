#pragma once

#include <optional>

#include <Eigen/Core>
#include <opencv2/core/types.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace agv_nav_pallet_detection_yolo
{

using Point = pcl::PointXYZ;
using PointCloud = pcl::PointCloud<Point>;

struct RegistrationConfig
{
  double roi_inset_fraction{0.08};
  double min_range{0.15};
  double max_range{8.0};
  double voxel_size{0.02};
  std::size_t minimum_points{80};
  double cluster_tolerance{0.08};
  std::size_t minimum_cluster_points{50};
  std::size_t maximum_cluster_points{200000};
  int icp_iterations{50};
  double icp_max_correspondence_distance{0.15};
  double maximum_fitness{0.03};
};

struct RegistrationResult
{
  Eigen::Matrix4f transform{Eigen::Matrix4f::Identity()};
  double fitness{0.0};
};

PointCloud::Ptr extractOrganizedRoi(
  const PointCloud & cloud,
  int image_width,
  int image_height,
  const cv::Rect & box,
  const RegistrationConfig & config);

std::optional<RegistrationResult> registerPallet(
  const PointCloud & observation,
  const PointCloud & model,
  const RegistrationConfig & config);

}  // namespace agv_nav_pallet_detection_yolo
