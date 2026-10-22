#include <agv_nav_pallet_detection_yolo/pallet_registration.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <Eigen/Eigenvalues>
#include <pcl/common/centroid.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/icp.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

namespace agv_nav_pallet_detection_yolo
{
namespace
{

PointCloud::Ptr filteredCloud(const PointCloud & input, const RegistrationConfig & config)
{
  auto source = std::make_shared<PointCloud>(input);
  auto voxelized = std::make_shared<PointCloud>();
  pcl::VoxelGrid<Point> voxel;
  voxel.setInputCloud(source);
  const float leaf = static_cast<float>(config.voxel_size);
  voxel.setLeafSize(leaf, leaf, leaf);
  voxel.filter(*voxelized);

  if (voxelized->size() < config.minimum_points) {
    return voxelized;
  }
  auto denoised = std::make_shared<PointCloud>();
  pcl::StatisticalOutlierRemoval<Point> outlier_filter;
  outlier_filter.setInputCloud(voxelized);
  outlier_filter.setMeanK(std::min<int>(30, static_cast<int>(voxelized->size()) - 1));
  outlier_filter.setStddevMulThresh(1.5);
  outlier_filter.filter(*denoised);
  return denoised;
}

PointCloud::Ptr largestCluster(const PointCloud::Ptr & cloud, const RegistrationConfig & config)
{
  auto tree = std::make_shared<pcl::search::KdTree<Point>>();
  tree->setInputCloud(cloud);
  std::vector<pcl::PointIndices> clusters;
  pcl::EuclideanClusterExtraction<Point> extraction;
  extraction.setClusterTolerance(config.cluster_tolerance);
  extraction.setMinClusterSize(static_cast<int>(config.minimum_cluster_points));
  extraction.setMaxClusterSize(static_cast<int>(config.maximum_cluster_points));
  extraction.setSearchMethod(tree);
  extraction.setInputCloud(cloud);
  extraction.extract(clusters);
  if (clusters.empty()) {
    return {};
  }
  const auto largest = std::max_element(
    clusters.begin(), clusters.end(),
    [](const auto & left, const auto & right) {return left.indices.size() < right.indices.size();});
  auto result = std::make_shared<PointCloud>();
  result->reserve(largest->indices.size());
  for (const int index : largest->indices) {
    result->push_back((*cloud)[index]);
  }
  return result;
}

float principalYaw(const PointCloud & cloud, const Eigen::Vector4f & centroid)
{
  Eigen::Matrix2f covariance = Eigen::Matrix2f::Zero();
  for (const auto & point : cloud) {
    const Eigen::Vector2f delta(point.x - centroid.x(), point.y - centroid.y());
    covariance += delta * delta.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2f> solver(covariance);
  const Eigen::Vector2f axis = solver.eigenvectors().col(1);
  return std::atan2(axis.y(), axis.x());
}

}  // namespace

PointCloud::Ptr extractOrganizedRoi(
  const PointCloud & cloud,
  int image_width,
  int image_height,
  const cv::Rect & box,
  const RegistrationConfig & config)
{
  auto result = std::make_shared<PointCloud>();
  if (image_width <= 0 || image_height <= 0 ||
    cloud.width != static_cast<std::uint32_t>(image_width) ||
    cloud.height != static_cast<std::uint32_t>(image_height))
  {
    return result;
  }

  const int inset_x = static_cast<int>(std::round(box.width * config.roi_inset_fraction));
  const int inset_y = static_cast<int>(std::round(box.height * config.roi_inset_fraction));
  const cv::Rect image_bounds(0, 0, image_width, image_height);
  const cv::Rect roi(
    box.x + inset_x, box.y + inset_y,
    std::max(0, box.width - 2 * inset_x), std::max(0, box.height - 2 * inset_y));
  const cv::Rect clipped = roi & image_bounds;
  result->reserve(static_cast<std::size_t>(clipped.area()));
  for (int row = clipped.y; row < clipped.y + clipped.height; ++row) {
    for (int column = clipped.x; column < clipped.x + clipped.width; ++column) {
      const auto & point = cloud.at(column, row);
      const double range = std::sqrt(point.x * point.x + point.y * point.y + point.z * point.z);
      if (pcl::isFinite(point) && range >= config.min_range && range <= config.max_range) {
        result->push_back(point);
      }
    }
  }
  result->width = static_cast<std::uint32_t>(result->size());
  result->height = 1;
  if (result->size() < config.minimum_points) {
    result->clear();
  }
  return result;
}

std::optional<RegistrationResult> registerPallet(
  const PointCloud & observation,
  const PointCloud & model,
  const RegistrationConfig & config)
{
  if (observation.size() < config.minimum_points || model.size() < config.minimum_points) {
    return std::nullopt;
  }
  const auto filtered = filteredCloud(observation, config);
  if (filtered->size() < config.minimum_points) {
    return std::nullopt;
  }
  const auto cluster = largestCluster(filtered, config);
  if (!cluster || cluster->size() < config.minimum_cluster_points) {
    return std::nullopt;
  }

  Eigen::Vector4f observation_centroid;
  Eigen::Vector4f model_centroid;
  pcl::compute3DCentroid(*cluster, observation_centroid);
  pcl::compute3DCentroid(model, model_centroid);
  const float yaw = principalYaw(*cluster, observation_centroid) - principalYaw(model, model_centroid);
  Eigen::Matrix4f initial = Eigen::Matrix4f::Identity();
  initial.block<3, 3>(0, 0) =
    Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
  initial.block<3, 1>(0, 3) = observation_centroid.head<3>() -
    initial.block<3, 3>(0, 0) * model_centroid.head<3>();

  auto model_ptr = std::make_shared<PointCloud>(model);
  pcl::IterativeClosestPoint<Point, Point> icp;
  icp.setInputSource(model_ptr);
  icp.setInputTarget(cluster);
  icp.setMaximumIterations(config.icp_iterations);
  icp.setMaxCorrespondenceDistance(config.icp_max_correspondence_distance);
  PointCloud aligned;
  icp.align(aligned, initial);
  if (!icp.hasConverged() || !std::isfinite(icp.getFitnessScore()) ||
    icp.getFitnessScore() > config.maximum_fitness)
  {
    return std::nullopt;
  }
  const Eigen::Matrix4f transform = icp.getFinalTransformation();
  if (!transform.allFinite()) {
    return std::nullopt;
  }
  return RegistrationResult{transform, icp.getFitnessScore()};
}

}  // namespace agv_nav_pallet_detection_yolo
