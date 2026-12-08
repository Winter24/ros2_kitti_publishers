#ifndef ROS2_KITTI_PUBLISHERS__POINTCLOUD_DECIMATION_HPP_
#define ROS2_KITTI_PUBLISHERS__POINTCLOUD_DECIMATION_HPP_

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace ros2_kitti_publishers
{

inline std::vector<uint8_t> decimate_point_records(
  const std::vector<uint8_t> & data, std::size_t point_step, std::size_t stride)
{
  if (point_step == 0 || stride == 0) {
    throw std::invalid_argument("point_step and stride must be positive");
  }
  const std::size_t point_count = data.size() / point_step;
  const std::size_t kept_count = (point_count + stride - 1) / stride;
  std::vector<uint8_t> output;
  output.reserve(kept_count * point_step);
  for (std::size_t index = 0; index < point_count; index += stride) {
    const auto begin = data.begin() + static_cast<std::ptrdiff_t>(index * point_step);
    output.insert(output.end(), begin, begin + static_cast<std::ptrdiff_t>(point_step));
  }
  return output;
}

}  // namespace ros2_kitti_publishers

#endif  // ROS2_KITTI_PUBLISHERS__POINTCLOUD_DECIMATION_HPP_
