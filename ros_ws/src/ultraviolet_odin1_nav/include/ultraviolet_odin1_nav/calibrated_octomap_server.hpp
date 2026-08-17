#ifndef ULTRAVIOLET_ODIN1_NAV__CALIBRATED_OCTOMAP_SERVER_HPP_
#define ULTRAVIOLET_ODIN1_NAV__CALIBRATED_OCTOMAP_SERVER_HPP_

#include <octomap_server/octomap_server.hpp>
#include <rclcpp/node_interfaces/node_parameters_interface.hpp>

#include <cstdint>

namespace ultraviolet_odin1_nav
{

enum class MappingPointClass : uint8_t
{
  kDiscard,
  kGround,
  kObstacle,
};

/// OctoMap Server with deterministic ground classification in the robot frame.
class CalibratedOctomapServer : public octomap_server::OctomapServer
{
public:
  explicit CalibratedOctomapServer(const rclcpp::NodeOptions & node_options);

  void insertCloudCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) override;

  static MappingPointClass classifyPoint(
    double x, double y, double z,
    double minimum_x, double maximum_x,
    double minimum_y, double maximum_y,
    double minimum_z, double maximum_z,
    double ground_maximum_z);

protected:
  void insertScan(
    const tf2::Vector3 & sensor_origin,
    const PCLPointCloud & ground,
    const PCLPointCloud & nonground) override;

private:
  static bool hasNeighbor(
    const octomap::OcTreeKey & key,
    const octomap::KeySet & candidates);

  double ground_maximum_z_;
  int obstacle_confirmation_scans_;
  octomap::KeySet previous_obstacle_candidates_;
  uint64_t scan_count_{0};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
};

}  // namespace ultraviolet_odin1_nav

#endif  // ULTRAVIOLET_ODIN1_NAV__CALIBRATED_OCTOMAP_SERVER_HPP_
