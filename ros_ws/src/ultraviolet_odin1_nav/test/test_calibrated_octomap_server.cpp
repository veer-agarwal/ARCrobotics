#include "ultraviolet_odin1_nav/calibrated_octomap_server.hpp"

#include <gtest/gtest.h>

#include <memory>
#include <vector>

namespace
{

using ultraviolet_odin1_nav::CalibratedOctomapServer;
using ultraviolet_odin1_nav::MappingPointClass;

class TestableCalibratedOctomapServer : public CalibratedOctomapServer
{
public:
  explicit TestableCalibratedOctomapServer(const rclcpp::NodeOptions & options)
  : CalibratedOctomapServer(options) {}

  void insertTestScan(
    const tf2::Vector3 & origin,
    const PCLPointCloud & ground,
    const PCLPointCloud & obstacle)
  {
    insertScan(origin, ground, obstacle);
  }

  bool isKnown(double x, double y, double z) const
  {
    return octree_->search(x, y, z) != nullptr;
  }

  bool isOccupied(double x, double y, double z) const
  {
    const auto * node = octree_->search(x, y, z);
    return node != nullptr && octree_->isNodeOccupied(node);
  }
};

CalibratedOctomapServer::PCLPoint point(float x, float y, float z)
{
  CalibratedOctomapServer::PCLPoint result;
  result.x = x;
  result.y = y;
  result.z = z;
  return result;
}

rclcpp::NodeOptions testOptions()
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {
      rclcpp::Parameter("frame_id", "odom"),
      rclcpp::Parameter("base_frame_id", "turret_link"),
      rclcpp::Parameter("resolution", 0.1),
      rclcpp::Parameter("sensor_model.max_range", 5.0),
      rclcpp::Parameter("filter_ground_plane", false),
      rclcpp::Parameter("calibrated_ground_max_height", 0.04),
      rclcpp::Parameter("point_cloud_min_z", -0.04),
      rclcpp::Parameter("point_cloud_max_z", 0.50),
      rclcpp::Parameter("latch", false),
    });
  return options;
}

TEST(CalibratedOctomapServer, ClassifiesInCalibratedHeightBand)
{
  EXPECT_EQ(
    CalibratedOctomapServer::classifyPoint(
      1.0, 0.0, 0.04, -2.0, 2.0, -2.0, 2.0, -0.04, 0.50, 0.04),
    MappingPointClass::kGround);
  EXPECT_EQ(
    CalibratedOctomapServer::classifyPoint(
      1.0, 0.0, 0.041, -2.0, 2.0, -2.0, 2.0, -0.04, 0.50, 0.04),
    MappingPointClass::kObstacle);
  EXPECT_EQ(
    CalibratedOctomapServer::classifyPoint(
      1.0, 0.0, -0.05, -2.0, 2.0, -2.0, 2.0, -0.04, 0.50, 0.04),
    MappingPointClass::kDiscard);
}

TEST(CalibratedOctomapServer, GroundEndpointBecomesFree)
{
  auto server = std::make_shared<TestableCalibratedOctomapServer>(testOptions());
  CalibratedOctomapServer::PCLPointCloud ground;
  CalibratedOctomapServer::PCLPointCloud obstacles;
  ground.push_back(point(1.0F, 0.0F, 0.0F));

  server->insertTestScan(tf2::Vector3(0.0, 0.0, 0.15), ground, obstacles);

  EXPECT_TRUE(server->isKnown(1.0, 0.0, 0.0));
  EXPECT_FALSE(server->isOccupied(1.0, 0.0, 0.0));
}

TEST(CalibratedOctomapServer, ObstacleWinsOverGroundInOneScan)
{
  auto server = std::make_shared<TestableCalibratedOctomapServer>(testOptions());
  CalibratedOctomapServer::PCLPointCloud ground;
  CalibratedOctomapServer::PCLPointCloud obstacles;
  ground.push_back(point(1.0F, 0.0F, 0.0F));
  obstacles.push_back(point(1.0F, 0.0F, 0.0F));

  server->insertTestScan(tf2::Vector3(0.0, 0.0, 0.15), ground, obstacles);

  EXPECT_TRUE(server->isOccupied(1.0, 0.0, 0.0));
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
