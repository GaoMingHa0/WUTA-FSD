#include "lidar_detection/dl_detector.hpp"
#include <stdexcept>

namespace lidar_detection
{

DLDetector::DLDetector(const std::string & model_path)
: model_path_(model_path)
{
  throw std::runtime_error("DLDetector not yet implemented. model_path: " + model_path_);
}

wuta_msgs::msg::ConeArray DLDetector::detect(const PointCloud::ConstPtr & /*cloud*/)
{

  return wuta_msgs::msg::ConeArray{};
}

}  // namespace lidar_detection
