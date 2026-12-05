#pragma once

#include "lidar_detection/detector_base.hpp"

namespace lidar_detection
{

class DLDetector : public IDetector
{
public:
  explicit DLDetector(const std::string & model_path);

  wuta_msgs::msg::ConeArray detect(const PointCloud::ConstPtr & cloud) override;

private:
  std::string model_path_;
};

}  // namespace lidar_detection
