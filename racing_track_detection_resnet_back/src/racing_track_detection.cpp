// Copyright (c) 2022, Horizon Robotics.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "racing_track_detection/racing_track_detection.h"

#include <fstream>
#include <string>

#include <opencv2/opencv.hpp>
#include "dnn_node/util/image_proc.h"
#include "hobot_cv/hobotcv_imgproc.h"

namespace {
int img_width = 640;
int img_height = 480;
int crop_left = 0;
int crop_right = 639;
int crop_top = 119;
int crop_bottom = 479;
int model_input_size = 224;
}

void prepare_nv12_tensor_without_padding(const char *image_data,
                                         int image_height,
                                         int image_width,
                                         hbDNNTensor *tensor) {
  auto &properties = tensor->properties;
  properties.tensorType = HB_DNN_IMG_TYPE_NV12;
  properties.tensorLayout = HB_DNN_LAYOUT_NCHW;
  auto &valid_shape = properties.validShape;
  valid_shape.numDimensions = 4;
  valid_shape.dimensionSize[0] = 1;
  valid_shape.dimensionSize[1] = 3;
  valid_shape.dimensionSize[2] = image_height;
  valid_shape.dimensionSize[3] = image_width;

  auto &aligned_shape = properties.alignedShape;
  aligned_shape = valid_shape;

  int32_t image_length = image_height * image_width * 3 / 2;

  hbSysAllocCachedMem(&tensor->sysMem[0], image_length);
  memcpy(tensor->sysMem[0].virAddr, image_data, image_length);

  hbSysFlushMem(&(tensor->sysMem[0]), HB_SYS_MEM_CACHE_CLEAN);
}

void prepare_nv12_tensor_without_padding(int image_height,
                                         int image_width,
                                         hbDNNTensor *tensor) {
  auto &properties = tensor->properties;
  properties.tensorType = HB_DNN_IMG_TYPE_NV12;
  properties.tensorLayout = HB_DNN_LAYOUT_NCHW;

  auto &valid_shape = properties.validShape;
  valid_shape.numDimensions = 4;
  valid_shape.dimensionSize[0] = 1;
  valid_shape.dimensionSize[1] = 3;
  valid_shape.dimensionSize[2] = image_height;
  valid_shape.dimensionSize[3] = image_width;

  auto &aligned_shape = properties.alignedShape;
  int32_t w_stride = ALIGN_16(image_width);
  aligned_shape.numDimensions = 4;
  aligned_shape.dimensionSize[0] = 1;
  aligned_shape.dimensionSize[1] = 3;
  aligned_shape.dimensionSize[2] = image_height;
  aligned_shape.dimensionSize[3] = w_stride;

  int32_t image_length = image_height * w_stride * 3 / 2;
  hbSysAllocCachedMem(&tensor->sysMem[0], image_length);
}

TrackDetectionNode::TrackDetectionNode(const std::string& node_name,
                                       const NodeOptions& options)
  : DnnNode(node_name, options) {
  this->declare_parameter<std::string>("model_path", model_path_);
  this->declare_parameter<std::string>("sub_img_topic", sub_img_topic_);
  this->declare_parameter<int>("img_width", img_width);
  this->declare_parameter<int>("img_height", img_height);
  this->declare_parameter<int>("crop_left", crop_left);
  this->declare_parameter<int>("crop_right", crop_right);
  this->declare_parameter<int>("crop_top", crop_top);
  this->declare_parameter<int>("crop_bottom", crop_bottom);
  this->declare_parameter<int>("model_input_size", model_input_size);

  this->get_parameter("model_path", model_path_);
  this->get_parameter("sub_img_topic", sub_img_topic_);
  this->get_parameter("img_width", img_width);
  this->get_parameter("img_height", img_height);
  this->get_parameter("crop_left", crop_left);
  this->get_parameter("crop_right", crop_right);
  this->get_parameter("crop_top", crop_top);
  this->get_parameter("crop_bottom", crop_bottom);
  this->get_parameter("model_input_size", model_input_size);

  if (Init() != 0) {
    RCLCPP_ERROR(rclcpp::get_logger("TrackDetectionNode"), "Init failed!");
  }

  rclcpp::QoS qos(1);
  qos.reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);

  publisher_ =
    this->create_publisher<ai_msgs::msg::PerceptionTargets>("racing_track_center_detection_back", 1);
  subscriber_hbmem_ =
    this->create_subscription<hbm_img_msgs::msg::HbmMsg1080P>(
      sub_img_topic_,
      qos,
      std::bind(&TrackDetectionNode::subscription_callback,
      this,
      std::placeholders::_1));
}

TrackDetectionNode::~TrackDetectionNode() {

}

int TrackDetectionNode::SetNodePara() {
  if (!dnn_node_para_ptr_) {
    return -1;
  }
  RCLCPP_INFO(rclcpp::get_logger("TrackDetectionNode"), "path:%s\n", model_path_.c_str());
  dnn_node_para_ptr_->model_file = model_path_;
  dnn_node_para_ptr_->model_task_type = model_task_type_;
  dnn_node_para_ptr_->task_num = 4;
  return 0;
}

int TrackDetectionNode::PostProcess(
  const std::shared_ptr<DnnNodeOutput> &outputs) {
  std::shared_ptr<LineCoordinateParser> line_coordinate_parser =
      std::make_shared<LineCoordinateParser>();
  std::shared_ptr<LineCoordinateResult> result =
      std::make_shared<LineCoordinateResult>();
  line_coordinate_parser->Parse(result, outputs->output_tensors[0]);
  float x = result->x;
  float y = result->y;
  RCLCPP_INFO(rclcpp::get_logger("TrackDetectionNode"),
               "post coor x: %d    y:%d", int(x), int(y));
  ai_msgs::msg::PerceptionTargets::UniquePtr msg(
        new ai_msgs::msg::PerceptionTargets());
  msg->set__header(*outputs->msg_header);
  ai_msgs::msg::Target target;
  target.set__type("track_center");
  ai_msgs::msg::Point track_center;

  geometry_msgs::msg::Point32 pt;
  pt.set__x(x);
  pt.set__y(y);
  track_center.point.emplace_back(pt);
  track_center.point.emplace_back(pt);
  std::vector<ai_msgs::msg::Point> tar_points;
  tar_points.push_back(track_center);
  target.set__points(tar_points);
  msg->targets.emplace_back(target);
  publisher_->publish(std::move(msg));
  return 0;
}

void TrackDetectionNode::subscription_callback(
    const hbm_img_msgs::msg::HbmMsg1080P::SharedPtr msg) {
  int ret = 0;
  if (!msg || !rclcpp::ok()) {
    return;
  }

  auto model_manage = GetModel();
  if (!model_manage) {
    RCLCPP_ERROR(rclcpp::get_logger("TrackDetectionNode"), "Invalid model");
    return;
  }

  hbDNNRoi roi;
  roi.left = crop_left;
  roi.top = crop_top;
  roi.right = crop_right - 1;
  roi.bottom = crop_bottom - 1;
  hbDNNTensor input_tensor;

  cv::Mat img_mat(msg->height * 3 / 2, msg->width, CV_8UC1, (void*)(msg->data.data()));
  cv::Range rowRange(crop_top, crop_bottom);
  cv::Range colRange(crop_left, crop_right);
  cv::Mat crop_img_mat = hobot_cv::hobotcv_crop(img_mat, msg->height, msg->width, model_input_size, model_input_size, rowRange, colRange);

  std::shared_ptr<hobot::easy_dnn::NV12PyramidInput> pyramid = nullptr;
  pyramid = hobot::dnn_node::ImageProc::GetNV12PyramidFromNV12Img(
      reinterpret_cast<const char*>(crop_img_mat.data),
      model_input_size,
      model_input_size,
      model_input_size,
      model_input_size);
  if (!pyramid) {
    RCLCPP_ERROR(rclcpp::get_logger("TrackDetectionNode"), "Get Nv12 pym fail!");
    return;
  }
  std::vector<std::shared_ptr<DNNInput>> inputs;
  auto rois = std::make_shared<std::vector<hbDNNRoi>>();
  roi.left = 0;
  roi.top = 0;
  roi.right = model_input_size;
  roi.bottom = model_input_size;
  rois->push_back(roi);

  for (size_t i = 0; i < rois->size(); i++) {
    for (int32_t j = 0; j < model_manage->GetInputCount(); j++) {
      inputs.push_back(pyramid);
    }
  }

  auto dnn_output = std::make_shared<DnnNodeOutput>();
  dnn_output->msg_header = std::make_shared<std_msgs::msg::Header>();
  dnn_output->msg_header->set__frame_id(std::to_string(msg->index));
  dnn_output->msg_header->set__stamp(msg->time_stamp);
  ret = Predict(inputs, dnn_output, rois);
}

int TrackDetectionNode::Predict(
  std::vector<std::shared_ptr<DNNInput>> &dnn_inputs,
  const std::shared_ptr<DnnNodeOutput> &output,
  const std::shared_ptr<std::vector<hbDNNRoi>> rois) {
  RCLCPP_INFO(rclcpp::get_logger("TrackDetectionNode"), "input size:%d roi size:%d", dnn_inputs.size(), rois->size());
  return Run(dnn_inputs,
             output,
             rois,
             false);
}

int32_t LineCoordinateParser::Parse(
    std::shared_ptr<LineCoordinateResult> &output,
    std::shared_ptr<DNNTensor> &output_tensor) {
  if (!output_tensor) {
    RCLCPP_ERROR(rclcpp::get_logger("TrackDetectionNode"), "invalid out tensor");
    rclcpp::shutdown();
  }
  std::shared_ptr<LineCoordinateResult> result;
  if (!output) {
    result = std::make_shared<LineCoordinateResult>();
    output = result;
  } else {
    result = std::dynamic_pointer_cast<LineCoordinateResult>(output);
  }
  DNNTensor &tensor = *output_tensor;
  const int32_t *shape = tensor.properties.validShape.dimensionSize;
  RCLCPP_DEBUG(rclcpp::get_logger("TrackDetectionNode"),
               "PostProcess shape[1]: %d shape[2]: %d shape[3]: %d",
               shape[1],
               shape[2],
               shape[3]);
  hbSysFlushMem(&(tensor.sysMem[0]), HB_SYS_MEM_CACHE_INVALIDATE);
  float x = reinterpret_cast<float *>(tensor.sysMem[0].virAddr)[0];
  float y = reinterpret_cast<float *>(tensor.sysMem[0].virAddr)[1];

  result->x = x * (crop_right - crop_left) + crop_left;
  result->y = y * (crop_bottom - crop_top) + crop_top;

  RCLCPP_INFO(rclcpp::get_logger("TrackDetectionNode"),
               "coor rawx: %f,  rawy:%f, x: %f    y:%f", x, y, result->x, result->y);
  return 0;
}

int main(int argc, char* argv[]) {

  rclcpp::init(argc, argv);

  rclcpp::spin(std::make_shared<TrackDetectionNode>("GetLineCoordinate_back"));

  rclcpp::shutdown();

  RCLCPP_WARN(rclcpp::get_logger("TrackDetectionNode"), "Pkg exit.");
  return 0;
}