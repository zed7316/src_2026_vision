// Copyright (c) 2022，Horizon Robotics.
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

#ifndef RACING_OBSTACLE_DETECTION_PARSER_H
#define RACING_OBSTACLE_DETECTION_PARSER_H

#include "dnn_node/dnn_node_data.h"

namespace hobot {
namespace dnn_node {
namespace racing_obstacle_detection {
// 定义算法输出数据类型
struct YoloV5Result {
  // 目标类别ID
  int id;
  // 目标检测框
  float xmin;
  float ymin;
  float xmax;
  float ymax;
  // 检测结果的置信度
  float score;
  // 目标类别
  std::string class_name;

  YoloV5Result(int id_,
               float xmin_,
               float ymin_,
               float xmax_,
               float ymax_,
               float score_,
               std::string class_name_)
      : id(id_),
        xmin(xmin_),
        ymin(ymin_),
        xmax(xmax_),
        ymax(ymax_),
        score(score_),
        class_name(class_name_) {}

  friend bool operator>(const YoloV5Result &lhs, const YoloV5Result &rhs) {
    return (lhs.score > rhs.score);
  }
};

struct PTQYolo5Config {
  std::vector<int> strides;
  std::vector<std::vector<std::pair<double, double>>> anchors_table;
  int class_num;
  std::vector<std::string> class_names;
  std::vector<std::vector<float>> dequantize_scale;
};

int32_t Parse(
    const std::shared_ptr<hobot::dnn_node::DnnNodeOutput> &node_output,
    std::vector<std::shared_ptr<YoloV5Result>> &results,
    PTQYolo5Config &yolo5_config);


}  // namespace line_follower_detection
}  // namespace dnn_node
}  // namespace hobot

#endif //RACING_OBSTACLE_DETECTION_PARSER_H