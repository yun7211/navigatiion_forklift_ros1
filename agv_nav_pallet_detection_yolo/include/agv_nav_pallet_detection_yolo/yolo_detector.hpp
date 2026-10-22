#pragma once

#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>

namespace agv_nav_pallet_detection_yolo
{

struct Detection
{
  int class_id;
  float confidence;
  cv::Rect box;
};

struct LetterboxTransform
{
  float scale{1.0F};
  int pad_x{0};
  int pad_y{0};
  cv::Size input_size;
};

class YoloDetector
{
public:
  YoloDetector(
    const std::string & model_path,
    cv::Size input_size,
    float confidence_threshold,
    float nms_threshold,
    int class_count);

  std::vector<Detection> infer(const cv::Mat & image);

  static cv::Mat letterbox(
    const cv::Mat & image, cv::Size input_size, LetterboxTransform & transform);

  static std::vector<Detection> decode(
    const cv::Mat & output,
    cv::Size original_size,
    const LetterboxTransform & transform,
    float confidence_threshold,
    float nms_threshold,
    int class_count);

private:
  cv::dnn::Net network_;
  cv::Size input_size_;
  float confidence_threshold_;
  float nms_threshold_;
  int class_count_;
};

}  // namespace agv_nav_pallet_detection_yolo
