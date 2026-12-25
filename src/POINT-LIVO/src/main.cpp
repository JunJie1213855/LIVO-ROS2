#include "LIVMapper.h"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<rclcpp::Node>("laserMapping");
    LIVMapper mapper(node);
    mapper.initializeSubscribersAndPublishers(node);
    mapper.run();
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("point_livo"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
