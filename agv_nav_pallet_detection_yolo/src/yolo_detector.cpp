#include <agv_nav_pallet_detection_yolo/yolo_detector.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>

#include <opencv2/imgproc.hpp>

namespace agv_nav_pallet_detection_yolo
{

YoloDetector::YoloDetector(
  const std::string & model_path,
  cv::Size input_size,
  float confidence_threshold,
  float nms_threshold,
  int class_count)
: input_size_(input_size),
  confidence_threshold_(confidence_threshold),
  nms_threshold_(nms_threshold),
  class_count_(class_count)
{
  if (model_path.empty() || !std::ifstream(model_path).good()) {
    throw std::runtime_error("YOLO ONNX model is missing or unreadable: " + model_path);
  }
  if (input_size.width <= 0 || input_size.height <= 0 || class_count <= 0) {
    throw std::invalid_argument("YOLO input size and class count must be positive");
  }
  network_ = cv::dnn::readNetFromONNX(model_path);
  if (network_.empty()) {
    throw std::runtime_error("OpenCV could not load YOLO ONNX model: " + model_path);
  }
  const cv::Mat probe(input_size_, CV_8UC3, cv::Scalar::all(0));
  network_.setInput(cv::dnn::blobFromImage(
    probe, 1.0 / 255.0, input_size_, cv::Scalar(), true, false, CV_32F));
  const cv::Mat output = network_.forward();
  if (output.dims != 3 || output.size[0] != 1 ||
    output.size[1] != 4 + class_count_ || output.type() != CV_32F)
  {
    throw std::runtime_error("Unsupported YOLO model output; expected float tensor [1, 4+C, N]");
  }
}

cv::Mat YoloDetector::letterbox(
  const cv::Mat & image, cv::Size input_size, LetterboxTransform & transform)
{
  if (image.empty() || input_size.width <= 0 || input_size.height <= 0) {
    throw std::invalid_argument("Cannot letterbox an empty image or invalid input size");
  }
  transform.scale = std::min(
    static_cast<float>(input_size.width) / image.cols,
    static_cast<float>(input_size.height) / image.rows);
  const cv::Size resized_size{
    static_cast<int>(std::round(image.cols * transform.scale)),
    static_cast<int>(std::round(image.rows * transform.scale))};
  transform.pad_x = (input_size.width - resized_size.width) / 2;
  transform.pad_y = (input_size.height - resized_size.height) / 2;
  transform.input_size = input_size;

  cv::Mat resized;
  cv::resize(image, resized, resized_size);
  cv::Mat result(input_size, image.type(), cv::Scalar::all(114));
  resized.copyTo(result(cv::Rect(transform.pad_x, transform.pad_y, resized.cols, resized.rows)));
  return result;
}

std::vector<Detection> YoloDetector::decode(
  const cv::Mat & output,
  cv::Size original_size,
  const LetterboxTransform & transform,
  float confidence_threshold,
  float nms_threshold,
  int class_count)
{
  if (output.dims != 3 || output.size[0] != 1 ||
    output.size[1] != 4 + class_count || output.type() != CV_32F)
  {
    throw std::runtime_error("Unsupported YOLO output; expected float tensor [1, 4+C, N]");
  }
  if (transform.scale <= 0.0F || original_size.width <= 0 || original_size.height <= 0) {
    throw std::invalid_argument("Invalid letterbox transform or original image size");
  }

  std::vector<cv::Rect> boxes;
  std::vector<float> confidences;
  std::vector<int> class_ids;
  const int detection_count = output.size[2];
  for (int column = 0; column < detection_count; ++column) {
    int best_class = -1;
    float best_score = 0.0F;
    for (int class_id = 0; class_id < class_count; ++class_id) {
      const float score = output.ptr<float>(0, 4 + class_id)[column];
      if (score > best_score) {
        best_score = score;
        best_class = class_id;
      }
    }
    if (best_class < 0 || best_score < confidence_threshold) {
      continue;
    }

    const float cx = output.ptr<float>(0, 0)[column];
    const float cy = output.ptr<float>(0, 1)[column];
    const float width = output.ptr<float>(0, 2)[column];
    const float height = output.ptr<float>(0, 3)[column];
    int left = static_cast<int>(std::round((cx - width * 0.5F - transform.pad_x) / transform.scale));
    int top = static_cast<int>(std::round((cy - height * 0.5F - transform.pad_y) / transform.scale));
    int right = static_cast<int>(std::round((cx + width * 0.5F - transform.pad_x) / transform.scale));
    int bottom = static_cast<int>(std::round((cy + height * 0.5F - transform.pad_y) / transform.scale));
    left = std::clamp(left, 0, original_size.width);
    top = std::clamp(top, 0, original_size.height);
    right = std::clamp(right, 0, original_size.width);
    bottom = std::clamp(bottom, 0, original_size.height);
    if (right <= left || bottom <= top) {
      continue;
    }
    boxes.emplace_back(left, top, right - left, bottom - top);
    confidences.push_back(best_score);
    class_ids.push_back(best_class);
  }

  std::vector<int> kept;
  cv::dnn::NMSBoxes(boxes, confidences, confidence_threshold, nms_threshold, kept);
  std::vector<Detection> detections;
  detections.reserve(kept.size());
  for (const int index : kept) {
    detections.push_back({class_ids[index], confidences[index], boxes[index]});
  }
  return detections;
}

std::vector<Detection> YoloDetector::infer(const cv::Mat & image)
{
  LetterboxTransform transform;
  const cv::Mat padded = letterbox(image, input_size_, transform);
  const cv::Mat blob = cv::dnn::blobFromImage(
    padded, 1.0 / 255.0, input_size_, cv::Scalar(), true, false, CV_32F);
  network_.setInput(blob);
  const cv::Mat output = network_.forward();
  return decode(
    output, image.size(), transform, confidence_threshold_, nms_threshold_, class_count_);
}

}  // namespace agv_nav_pallet_detection_yolo
