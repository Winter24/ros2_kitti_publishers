#include <cassert>
#include <cstdint>
#include <vector>

#include "ros2_kitti_publishers/pointcloud_decimation.hpp"

int main()
{
  const std::vector<uint8_t> records{
    0, 1, 2, 3,
    4, 5, 6, 7,
    8, 9, 10, 11,
    12, 13, 14, 15,
    16, 17, 18, 19,
    20, 21, 22, 23,
  };
  const auto output = ros2_kitti_publishers::decimate_point_records(records, 4, 4);
  const std::vector<uint8_t> expected{0, 1, 2, 3, 16, 17, 18, 19};
  assert(output == expected);
  return 0;
}
