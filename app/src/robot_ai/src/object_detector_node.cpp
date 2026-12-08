// object_detector_node.cpp — /camera/image_raw → NPU → /detections
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection2_d.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <vision_msgs/msg/object_hypothesis_with_pose.hpp>

#include "robot_ai/rknn_engine.hpp"
#include "robot_ai/yolo_postprocess.hpp"

namespace {
constexpr int kMaxConsecutiveInferenceErrors = 5;
const char* kCocoNames[80] = {
  "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck",
  "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench",
  "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra",
  "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
  "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove",
  "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup",
  "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange",
  "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
  "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
  "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
  "refrigerator", "book", "clock", "vase", "scissors", "teddy bear", "hair drier",
  "toothbrush"
};
}  // namespace

class ObjectDetectorNode : public rclcpp::Node {
public:
  explicit ObjectDetectorNode(const rclcpp::NodeOptions& opts = rclcpp::NodeOptions())
      : rclcpp::Node("object_detector", opts) {
    const std::string default_model =
        ament_index_cpp::get_package_share_directory("robot_ai") +
        "/model/yolov8n_fp16_rk3588.rknn";
    model_path_ = declare_parameter<std::string>("model_path", default_model);
    conf_thresh_ = static_cast<float>(declare_parameter<double>("conf_threshold", 0.5));
    nms_thresh_ = static_cast<float>(declare_parameter<double>("nms_threshold", 0.45));
    pub_annot_ = declare_parameter<bool>("publish_annotated_image", true);
    image_topic_ = declare_parameter<std::string>("image_topic", "/camera/image_raw");
    frame_id_ = declare_parameter<std::string>("frame_id", "mix415_optical_frame");

    RCLCPP_INFO(get_logger(), "Loading RKNN model: %s", model_path_.c_str());
    if (!engine_.init(model_path_)) {
      throw std::runtime_error("Failed to init RKNN engine");
    }
    model_w_ = engine_.input_width();
    model_h_ = engine_.input_height();
    RCLCPP_INFO(get_logger(), "Model: %dx%d, %d outputs, quant=%d",
                model_w_, model_h_, engine_.num_outputs(), engine_.is_quantized() ? 1 : 0);

    const auto image_qos = rclcpp::SensorDataQoS().keep_last(1);
    const auto output_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    sub_img_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic_, image_qos,
        std::bind(&ObjectDetectorNode::on_image, this, std::placeholders::_1));
    pub_dets_ = create_publisher<vision_msgs::msg::Detection2DArray>("/detections", output_qos);
    if (pub_annot_) {
      pub_annot_img_ = create_publisher<sensor_msgs::msg::Image>("/detection_image", output_qos);
    }
    RCLCPP_INFO(get_logger(), "Ready");
  }

private:
  void handleInferenceError(const std::string& message) {
    ++consecutive_inference_errors_;
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "%s (连续 %d 次)",
                          message.c_str(), consecutive_inference_errors_);
    if (consecutive_inference_errors_ < kMaxConsecutiveInferenceErrors) return;
    RCLCPP_WARN(get_logger(), "连续推理/后处理失败，释放并重新初始化 RKNN");
    engine_.release();
    if (!engine_.init(model_path_)) {
      RCLCPP_ERROR(get_logger(), "RKNN 恢复失败，将在后续连续错误后重试");
    } else {
      RCLCPP_INFO(get_logger(), "RKNN 恢复成功");
    }
    // 无论恢复是否成功都退避一轮，避免每帧执行昂贵的模型初始化。
    consecutive_inference_errors_ = 0;
  }

  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    try {
      cv::Mat frame = cv_bridge::toCvCopy(msg, "rgb8")->image;
      if (frame.empty() || frame.cols <= 0 || frame.rows <= 0 || frame.type() != CV_8UC3) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "收到空图像或非 RGB8 图像");
        return;
      }

      const float requested_scale = std::min(static_cast<float>(model_w_) / frame.cols,
                                             static_cast<float>(model_h_) / frame.rows);
      const int resized_w = std::clamp(
          static_cast<int>(std::lround(frame.cols * requested_scale)), 1, model_w_);
      const int resized_h = std::clamp(
          static_cast<int>(std::lround(frame.rows * requested_scale)), 1, model_h_);
      cv::Mat resized;
      cv::resize(frame, resized, cv::Size(resized_w, resized_h), 0.0, 0.0, cv::INTER_LINEAR);
      const int dw = model_w_ - resized_w;
      const int dh = model_h_ - resized_h;
      robot_ai::LetterboxTransform transform;
      transform.scale_x = static_cast<float>(resized_w) / frame.cols;
      transform.scale_y = static_cast<float>(resized_h) / frame.rows;
      transform.pad_x = dw / 2;
      transform.pad_y = dh / 2;
      cv::Mat letterbox;
      cv::copyMakeBorder(resized, letterbox, transform.pad_y, dh - transform.pad_y,
                         transform.pad_x, dw - transform.pad_x, cv::BORDER_CONSTANT,
                         cv::Scalar(0, 0, 0));
      if (!letterbox.isContinuous() || letterbox.total() * letterbox.elemSize() != engine_.input_size()) {
        handleInferenceError("Letterbox 输出尺寸或非连续内存与模型输入不匹配");
        return;
      }

      const auto t0 = std::chrono::steady_clock::now();
      if (!engine_.run(letterbox.data)) {
        handleInferenceError("Inference failed");
        return;
      }
      const double ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - t0).count();

      std::array<robot_ai::TensorView, 9> outputs{};
      for (int i = 0; i < 9; ++i) {
        const auto* output = engine_.output_buf(i);
        const auto& attr = engine_.output_attr(i);
        outputs[i].data = static_cast<const float*>(output->buf);
        outputs[i].element_count = output->size / sizeof(float);
        outputs[i].width_stride = attr.w_stride;
        for (int d = 0; d < 4; ++d) outputs[i].dims[d] = attr.dims[d];
      }
      std::vector<robot_ai::Detection> detections;
      std::string postprocess_error;
      if (!robot_ai::yolo_postprocess(outputs, transform, model_w_, model_h_, frame.cols,
                                      frame.rows, conf_thresh_, nms_thresh_, detections,
                                      postprocess_error)) {
        handleInferenceError("后处理失败: " + postprocess_error);
        return;
      }
      consecutive_inference_errors_ = 0;

      vision_msgs::msg::Detection2DArray array;
      array.header = msg->header;
      array.header.frame_id = frame_id_;
      for (const auto& d : detections) {
        vision_msgs::msg::Detection2D det;
        det.header = array.header;
        det.bbox.center.position.x = (d.x1 + d.x2) / 2.0;
        det.bbox.center.position.y = (d.y1 + d.y2) / 2.0;
        det.bbox.size_x = d.x2 - d.x1;
        det.bbox.size_y = d.y2 - d.y1;
        vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
        hypothesis.hypothesis.class_id = std::to_string(d.class_id);
        hypothesis.hypothesis.score = d.confidence;
        det.results.push_back(hypothesis);
        array.detections.push_back(det);
      }
      pub_dets_->publish(array);

      if (pub_annot_ && pub_annot_img_->get_subscription_count() > 0) {
        for (const auto& d : detections) {
          const auto p1 = cv::Point(static_cast<int>(std::lround(d.x1)),
                                    static_cast<int>(std::lround(d.y1)));
          const auto p2 = cv::Point(static_cast<int>(std::lround(d.x2)),
                                    static_cast<int>(std::lround(d.y2)));
          cv::rectangle(frame, p1, p2, cv::Scalar(0, 255, 0), 2);
          const char* label = d.class_id >= 0 && d.class_id < 80 ? kCocoNames[d.class_id] : "???";
          char text[64];
          snprintf(text, sizeof(text), "%s %.2f", label, d.confidence);
          cv::putText(frame, text, cv::Point(p1.x, std::max(0, p1.y - 5)),
                      cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 0), 2);
        }
        auto annotated = cv_bridge::CvImage(msg->header, "rgb8", frame).toImageMsg();
        annotated->header.frame_id = frame_id_;
        pub_annot_img_->publish(*annotated);
      }
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "%zu dets, %.1f ms",
                           detections.size(), ms);
    } catch (const cv_bridge::Exception& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "cv_bridge: %s", e.what());
    } catch (const cv::Exception& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "OpenCV: %s", e.what());
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "检测回调异常: %s", e.what());
    }
  }

  robot_ai::RknnEngine engine_;
  int model_w_ = 640, model_h_ = 640;
  float conf_thresh_ = 0.5f, nms_thresh_ = 0.45f;
  std::string model_path_, image_topic_, frame_id_;
  bool pub_annot_ = true;
  int consecutive_inference_errors_ = 0;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_img_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr pub_dets_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_annot_img_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ObjectDetectorNode>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("object_detector"), "初始化/运行失败: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
