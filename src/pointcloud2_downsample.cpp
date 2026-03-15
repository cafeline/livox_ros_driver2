//
// The MIT License (MIT)
//
// Copyright (c) 2022 Livox. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//

#include "pointcloud2_downsample.h"

#include <algorithm>

namespace livox_ros {

uint32_t NormalizeDownsampleStep(uint32_t downsample_step) {
  return downsample_step == 0 ? 1 : downsample_step;
}

std::vector<LivoxPointXyzrtlt> BuildDownsampledLivoxPoints(
    const StoragePacket& pkg, uint32_t downsample_step,
    uint32_t max_pointcloud2_points) {
  uint32_t normalized_step = NormalizeDownsampleStep(downsample_step);

  size_t points_num = pkg.points.size();
  if (pkg.points_num < points_num) {
    points_num = pkg.points_num;
  }

  if (max_pointcloud2_points > 0 &&
      points_num > static_cast<size_t>(max_pointcloud2_points)) {
    const uint32_t step_from_max = static_cast<uint32_t>(
        (points_num + max_pointcloud2_points - 1) / max_pointcloud2_points);
    normalized_step = std::max(normalized_step, step_from_max);
  }

  std::vector<LivoxPointXyzrtlt> points;
  if (points_num == 0) {
    return points;
  }

  const size_t reserved_points =
      (points_num + normalized_step - 1) / normalized_step;
  points.reserve(reserved_points);

  for (size_t i = 0; i < points_num; i += normalized_step) {
    LivoxPointXyzrtlt point;
    point.x = pkg.points[i].x;
    point.y = pkg.points[i].y;
    point.z = pkg.points[i].z;
    point.reflectivity = pkg.points[i].intensity;
    point.tag = pkg.points[i].tag;
    point.line = pkg.points[i].line;
    point.timestamp = static_cast<double>(pkg.points[i].offset_time);
    points.push_back(point);
  }

  return points;
}

}  // namespace livox_ros
