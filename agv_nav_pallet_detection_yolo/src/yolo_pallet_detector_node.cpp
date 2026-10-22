#include <agv_nav_pallet_detection_yolo/pallet_registration.hpp>
#include <agv_nav_pallet_detection_yolo/yolo_detector.hpp>

#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include <Eigen/Geometry>
#include <agv_nav_msgs/ObjectPose.h>
#include <agv_nav_msgs/ObjectPoseEstimation.h>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/PoseStamped.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <pcl/io/ply_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace agv_nav_pallet_detection_yolo
{

class YoloPalletDetectorNode
{
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<
    sensor_msgs::Image, sensor_msgs::PointCloud2>;

public:
  YoloPalletDetectorNode(ros::NodeHandle &nh, ros::NodeHandle &private_nh)
    : image_subscriber_(nh, "color/image_raw", 1),
      cloud_subscriber_(nh, "depth/color/points", 1),
      synchronizer_(SyncPolicy(10), image_subscriber_, cloud_subscriber_),
      tf_listener_(tf_buffer_)
  {
    std::string model_path;
    private_nh.param<std::string>("model_path", model_path, "");
    int input_width = 640;
    int input_height = 640;
    private_nh.param<int>("input_width", input_width, 640);
    private_nh.param<int>("input_height", input_height, 640);
    private_nh.param<double>("confidence_threshold", confidence_threshold_, 0.45);
    double nms_threshold = 0.45;
    private_nh.param<double>("nms_threshold", nms_threshold, 0.45);
    private_nh.param<int>("class_count", class_count_, 1);
    private_nh.param<int>("eur_pallet_class_id", eur_class_id_, 0);
    private_nh.param<int>("half_pallet_class_id", half_class_id_, -1);
    private_nh.param<std::string>("global_frame_id", global_frame_id_, "/world");
    if (global_frame_id_.empty()) {
      throw std::invalid_argument("global_frame_id must not be empty");
    }
    private_nh.param<double>("maximum_age", maximum_age_seconds_, 0.5);

    private_nh.param<double>("roi_inset_fraction", registration_config_.roi_inset_fraction, 0.08);
    private_nh.param<double>("min_range", registration_config_.min_range, 0.15);
    private_nh.param<double>("max_range", registration_config_.max_range, 8.0);
    private_nh.param<double>("voxel_size", registration_config_.voxel_size, 0.02);
    int minimum_points = 80;
    private_nh.param<int>("minimum_points", minimum_points, 80);
    registration_config_.minimum_points = static_cast<std::size_t>(minimum_points);
    private_nh.param<double>("cluster_tolerance", registration_config_.cluster_tolerance, 0.08);
    int minimum_cluster_points = 50;
    private_nh.param<int>("minimum_cluster_points", minimum_cluster_points, 50);
    registration_config_.minimum_cluster_points =
      static_cast<std::size_t>(minimum_cluster_points);
    private_nh.param<int>("icp_iterations", registration_config_.icp_iterations, 50);
    private_nh.param<double>("icp_max_correspondence_distance",
      registration_config_.icp_max_correspondence_distance, 0.15);
    private_nh.param<double>("maximum_fitness", registration_config_.maximum_fitness, 0.03);

    detector_ = std::make_unique<YoloDetector>(
      model_path, cv::Size(input_width, input_height),
      static_cast<float>(confidence_threshold_), static_cast<float>(nms_threshold), class_count_);

    std::string pallet_model_path;
    private_nh.param<std::string>("pallet_model_path", pallet_model_path, "");
    if (pallet_model_path.empty() || pcl::io::loadPLYFile(pallet_model_path, pallet_model_) < 0 ||
        pallet_model_.empty()) {
      throw std::runtime_error("Pallet PLY model is missing or unreadable: " + pallet_model_path);
    }

    publisher_ = nh.advertise<agv_nav_msgs::ObjectPose>("pallet_poses", 10);
    service_ = nh.advertiseService("pallet_estimation_service",
                                   &YoloPalletDetectorNode::handleActivation, this);
    camera_info_subscriber_ = nh.subscribe<sensor_msgs::CameraInfo>(
      "color/camera_info", 1, &YoloPalletDetectorNode::cameraInfoCallback, this);
    double synchronization_slop = 0.08;
    private_nh.param<double>("synchronization_slop", synchronization_slop, 0.08);
    synchronizer_.setMaxIntervalDuration(ros::Duration(synchronization_slop));
    synchronizer_.registerCallback(&YoloPalletDetectorNode::processPair, this);
  }

private:
  bool handleActivation(agv_nav_msgs::ObjectPoseEstimation::Request &request,
                        agv_nav_msgs::ObjectPoseEstimation::Response &response)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    active_ = request.active;
    requested_object_type_ = request.object.type;
    activation_time_ = ros::Time::now();
    response.result = 1;
    return true;
  }

  void cameraInfoCallback(const sensor_msgs::CameraInfoConstPtr &message)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    camera_info_ = message;
  }

  int objectTypeForClass(int class_id) const
  {
    if (class_id == eur_class_id_) {
      return agv_nav_msgs::ObjectType::EUR_PALLET;
    }
    if (half_class_id_ >= 0 && class_id == half_class_id_) {
      return agv_nav_msgs::ObjectType::HALF_PALLET;
    }
    return agv_nav_msgs::ObjectType::UNDEFINED;
  }

  void processPair(const sensor_msgs::ImageConstPtr &image,
                   const sensor_msgs::PointCloud2ConstPtr &cloud_message)
  {
    sensor_msgs::CameraInfoConstPtr camera_info;
    int requested_type;
    ros::Time activation_time;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!active_ || processing_) {
        return;
      }
      camera_info = camera_info_;
      requested_type = requested_object_type_;
      activation_time = activation_time_;
      processing_ = true;
    }
    const auto clear_processing = [this](void *) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      processing_ = false;
    };
    const std::unique_ptr<void, decltype(clear_processing)> guard(
      reinterpret_cast<void *>(1), clear_processing);

    const ros::Time stamp = image->header.stamp;
    if (stamp < activation_time || !camera_info ||
        camera_info->header.stamp < activation_time ||
        camera_info->width != image->width || camera_info->height != image->height) {
      return;
    }
    const double age = (ros::Time::now() - stamp).toSec();
    if (age > maximum_age_seconds_ || age < -maximum_age_seconds_) {
      return;
    }

    cv::Mat color;
    try {
      color = cv_bridge::toCvShare(image, "bgr8")->image;
    } catch (const cv_bridge::Exception &error) {
      ROS_WARN("D435 color conversion failed: %s", error.what());
      return;
    }

    PointCloud organized_cloud;
    pcl::fromROSMsg(*cloud_message, organized_cloud);
    std::vector<Detection> detections;
    try {
      detections = detector_->infer(color);
    } catch (const std::exception &error) {
      ROS_ERROR("YOLO inference rejected model output: %s", error.what());
      return;
    }

    for (const auto &detection : detections) {
      const int object_type = objectTypeForClass(detection.class_id);
      if (object_type == agv_nav_msgs::ObjectType::UNDEFINED ||
          (requested_type != object_type &&
           requested_type != agv_nav_msgs::ObjectType::UNKNOWN)) {
        continue;
      }
      const auto roi = extractOrganizedRoi(
        organized_cloud, static_cast<int>(image->width), static_cast<int>(image->height),
        detection.box, registration_config_);
      const auto registration = registerPallet(*roi, pallet_model_, registration_config_);
      if (!registration) {
        continue;
      }

      const Eigen::Matrix4f &transform = registration->transform;
      const Eigen::Quaternionf orientation(transform.block<3, 3>(0, 0));
      geometry_msgs::PoseStamped sensor_pose;
      sensor_pose.header = cloud_message->header;
      sensor_pose.pose.position.x = transform(0, 3);
      sensor_pose.pose.position.y = transform(1, 3);
      sensor_pose.pose.position.z = transform(2, 3);
      sensor_pose.pose.orientation.x = orientation.x();
      sensor_pose.pose.orientation.y = orientation.y();
      sensor_pose.pose.orientation.z = orientation.z();
      sensor_pose.pose.orientation.w = orientation.w();

      try {
        const std::string tf_target_frame =
          !global_frame_id_.empty() && global_frame_id_.front() == '/' ?
          global_frame_id_.substr(1) : global_frame_id_;
        const auto frame_transform = tf_buffer_.lookupTransform(
          tf_target_frame, cloud_message->header.frame_id, stamp, ros::Duration(0.2));
        agv_nav_msgs::ObjectPose result;
        tf2::doTransform(sensor_pose, result.pose, frame_transform);
        result.pose.header.frame_id = global_frame_id_;
        result.object.type = object_type;
        publisher_.publish(result);
        return;
      } catch (const tf2::TransformException &error) {
        ROS_WARN("Pallet pose TF rejected: %s", error.what());
      }
    }
  }

  message_filters::Subscriber<sensor_msgs::Image> image_subscriber_;
  message_filters::Subscriber<sensor_msgs::PointCloud2> cloud_subscriber_;
  message_filters::Synchronizer<SyncPolicy> synchronizer_;
  ros::Subscriber camera_info_subscriber_;
  ros::Publisher publisher_;
  ros::ServiceServer service_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<YoloDetector> detector_;
  PointCloud pallet_model_;
  RegistrationConfig registration_config_;
  std::mutex state_mutex_;
  sensor_msgs::CameraInfoConstPtr camera_info_;
  ros::Time activation_time_;
  bool active_{false};
  bool processing_{false};
  int requested_object_type_{0};
  int class_count_{1};
  int eur_class_id_{0};
  int half_class_id_{-1};
  double confidence_threshold_{0.45};
  double maximum_age_seconds_{0.5};
  std::string global_frame_id_{"/world"};
};

}  // namespace agv_nav_pallet_detection_yolo

int main(int argc, char **argv)
{
  ros::init(argc, argv, "yolo_pallet_detector_node");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");
  try {
    agv_nav_pallet_detection_yolo::YoloPalletDetectorNode node(nh, private_nh);
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL("%s", error.what());
    return 1;
  }
  return 0;
}
