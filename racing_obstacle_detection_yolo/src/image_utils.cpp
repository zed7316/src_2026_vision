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

#include "racing_obstacle_detection/image_utils.h"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "dnn/hb_sys.h"

static int32_t BGRToNv12(cv::Mat &bgr_mat, cv::Mat &img_nv12) {
  auto height = bgr_mat.rows;
  auto width = bgr_mat.cols;

  if (height % 2 || width % 2) {
    std::cerr << "input img height and width must aligned by 2!";
    return -1;
  }
  cv::Mat yuv_mat;
  cv::cvtColor(bgr_mat, yuv_mat, cv::COLOR_BGR2YUV_I420);
  if (yuv_mat.data == nullptr) {
    std::cerr << "yuv_mat.data is null pointer" << std::endl;
    return -1;
  }

  auto *yuv = yuv_mat.ptr<uint8_t>();
  if (yuv == nullptr) {
    std::cerr << "yuv is null pointer" << std::endl;
    return -1;
  }
  img_nv12 = cv::Mat(height * 3 / 2, width, CV_8UC1);
  auto *ynv12 = img_nv12.ptr<uint8_t>();

  int32_t uv_height = height / 2;
  int32_t uv_width = width / 2;

  memcpy(ynv12, yuv, height * width);

  uint8_t *uv_plane = ynv12 + height * width;
  for (int32_t i = 0; i < uv_height; i++) {
    for (int32_t j = 0; j < uv_width; j++) {
      uv_plane[i * width + j * 2] = yuv[height * width + i * uv_width + j];
      uv_plane[i * width + j * 2 + 1] =
          yuv[height * width + uv_height * uv_width + i * uv_width + j];
    }
  }
  return 0;
}

namespace ImageUtils {

std::shared_ptr<hobot::dnn_node::NV12PyramidInput> GetNV12Pyramid(
    cv::Mat &img, int32_t model_h, int32_t model_w) {
  int32_t height = img.rows;
  int32_t width = img.cols;
  if (height % 2 || width % 2) {
    std::cout << "input img height and width must aligned by 2, reshape..."
              << std::endl;
    height = height % 2 == 0 ? height : height + 1;
    width = width % 2 == 0 ? width : width + 1;
    cv::resize(img, img, cv::Size(width, height));
  }

  cv::Mat img_nv12 = cv::Mat(height * 3 / 2, width, CV_8UC1);
  if (BGRToNv12(img, img_nv12) < 0) {
    std::cout << "Convert bgr to nv12 failed!" << std::endl;
    return nullptr;
  }

  return hobot::dnn_node::ImageProc::GetNV12PyramidFromNV12Img(
      reinterpret_cast<const char *>(img_nv12.data),
      height, width, model_h, model_w);
}

}  // namespace ImageUtils