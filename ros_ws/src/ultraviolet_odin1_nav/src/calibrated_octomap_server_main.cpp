#include "ultraviolet_odin1_nav/calibrated_octomap_server.hpp"

#include <memory>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(
    std::make_shared<ultraviolet_odin1_nav::CalibratedOctomapServer>(
      rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}
