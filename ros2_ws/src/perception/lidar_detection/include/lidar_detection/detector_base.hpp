#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include "wuta_msgs/msg/cone_array.hpp"

namespace lidar_detection
{

using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

class IDetector
{
public:
  virtual ~IDetector() = default;

  virtual wuta_msgs::msg::ConeArray detect(const PointCloud::ConstPtr & cloud) = 0;
};

}  // namespace lidar_detection
