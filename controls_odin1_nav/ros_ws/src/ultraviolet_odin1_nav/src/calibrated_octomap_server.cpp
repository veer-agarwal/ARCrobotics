// Copyright 2026 Team Ultraviolet
//
// The insertion method is derived from octomap_server 2.3.1:
// Copyright 2010-2013, A. Hornung, University of Freiburg. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// * Redistributions of source code must retain the above copyright notice,
//   this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright notice,
//   this list of conditions and the following disclaimer in the documentation
//   and/or other materials provided with the distribution.
// * Neither the name of the Willow Garage nor the names of its contributors
//   may be used to endorse or promote products derived from this software
//   without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include "ultraviolet_odin1_nav/calibrated_octomap_server.hpp"

#include <pcl_conversions/pcl_conversions.h>
#include <pcl_ros/transforms.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

namespace ultraviolet_odin1_nav
{

namespace
{

rcl_interfaces::msg::ParameterDescriptor readOnlyDescriptor(const std::string & description)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = description;
  descriptor.read_only = true;
  return descriptor;
}

}  // namespace

CalibratedOctomapServer::CalibratedOctomapServer(
  const rclcpp::NodeOptions & node_options)
: OctomapServer(node_options),
  ground_maximum_z_(declare_parameter<double>(
      "calibrated_ground_max_height", 0.04,
      readOnlyDescriptor("Maximum ground height in the calibrated robot frame"))),
  obstacle_confirmation_scans_(declare_parameter<int>(
      "obstacle_confirmation_scans", 2,
      readOnlyDescriptor("Consecutive scans required before an obstacle voxel is occupied")))
{
  if (filter_ground_plane_) {
    throw std::invalid_argument(
            "filter_ground_plane must be false when calibrated height classification is active");
  }
  if (!std::isfinite(ground_maximum_z_) ||
    ground_maximum_z_ < point_cloud_min_z_ ||
    ground_maximum_z_ >= point_cloud_max_z_)
  {
    throw std::invalid_argument(
            "calibrated_ground_max_height must be within the point-cloud Z limits");
  }
  if (obstacle_confirmation_scans_ < 1 || obstacle_confirmation_scans_ > 2) {
    throw std::invalid_argument(
            "obstacle_confirmation_scans must be 1 or 2");
  }

  RCLCPP_INFO(
    get_logger(),
    "Using deterministic ground classification in '%s': %.3f m through %.3f m is free-only; "
    "higher points through %.3f m can mark obstacles after %d consecutive scan(s).",
    base_frame_id_.c_str(), point_cloud_min_z_, ground_maximum_z_, point_cloud_max_z_,
    obstacle_confirmation_scans_);

  parameter_callback_handle_ = add_on_set_parameters_callback(
    [](const std::vector<rclcpp::Parameter> & parameters) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & parameter : parameters) {
        if (parameter.get_name() == "filter_ground_plane" && parameter.as_bool()) {
          result.successful = false;
          result.reason =
          "filter_ground_plane must remain false when calibrated classification is active";
          break;
        }
      }
      return result;
    });
}

bool CalibratedOctomapServer::hasNeighbor(
  const octomap::OcTreeKey & key,
  const octomap::KeySet & candidates)
{
  constexpr int minimum_key = 0;
  constexpr int maximum_key = std::numeric_limits<octomap::key_type>::max();
  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dz = -1; dz <= 1; ++dz) {
        const int x = static_cast<int>(key[0]) + dx;
        const int y = static_cast<int>(key[1]) + dy;
        const int z = static_cast<int>(key[2]) + dz;
        if (x < minimum_key || x > maximum_key ||
          y < minimum_key || y > maximum_key ||
          z < minimum_key || z > maximum_key)
        {
          continue;
        }
        const octomap::OcTreeKey neighbor(
          static_cast<octomap::key_type>(x),
          static_cast<octomap::key_type>(y),
          static_cast<octomap::key_type>(z));
        if (candidates.find(neighbor) != candidates.end()) {
          return true;
        }
      }
    }
  }
  return false;
}

MappingPointClass CalibratedOctomapServer::classifyPoint(
  double x, double y, double z,
  double minimum_x, double maximum_x,
  double minimum_y, double maximum_y,
  double minimum_z, double maximum_z,
  double ground_maximum_z)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
    x < minimum_x || x > maximum_x ||
    y < minimum_y || y > maximum_y ||
    z < minimum_z || z > maximum_z)
  {
    return MappingPointClass::kDiscard;
  }

  return z <= ground_maximum_z ?
         MappingPointClass::kGround : MappingPointClass::kObstacle;
}

void CalibratedOctomapServer::insertCloudCallback(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud)
{
  geometry_msgs::msg::TransformStamped sensor_to_world;
  geometry_msgs::msg::TransformStamped sensor_to_base;
  geometry_msgs::msg::TransformStamped base_to_world;
  try {
    sensor_to_world = tf2_buffer_->lookupTransform(
      world_frame_id_, cloud->header.frame_id, cloud->header.stamp,
      rclcpp::Duration::from_seconds(1.0));
    sensor_to_base = tf2_buffer_->lookupTransform(
      base_frame_id_, cloud->header.frame_id, cloud->header.stamp,
      rclcpp::Duration::from_seconds(1.0));
    base_to_world = tf2_buffer_->lookupTransform(
      world_frame_id_, base_frame_id_, cloud->header.stamp,
      rclcpp::Duration::from_seconds(1.0));
  } catch (const tf2::TransformException & error) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Cannot classify mapping cloud at its source time: %s", error.what());
    return;
  }

  PCLPointCloud sensor_cloud;
  PCLPointCloud base_cloud;
  pcl::fromROSMsg(*cloud, sensor_cloud);
  pcl_ros::transformPointCloud(sensor_cloud, base_cloud, sensor_to_base);

  PCLPointCloud ground_base;
  PCLPointCloud obstacle_base;
  ground_base.header = base_cloud.header;
  obstacle_base.header = base_cloud.header;
  ground_base.reserve(base_cloud.size());
  obstacle_base.reserve(base_cloud.size());

  for (const auto & point : base_cloud) {
    switch (classifyPoint(
        point.x, point.y, point.z,
        point_cloud_min_x_, point_cloud_max_x_,
        point_cloud_min_y_, point_cloud_max_y_,
        point_cloud_min_z_, point_cloud_max_z_,
        ground_maximum_z_))
    {
      case MappingPointClass::kGround:
        ground_base.push_back(point);
        break;
      case MappingPointClass::kObstacle:
        obstacle_base.push_back(point);
        break;
      case MappingPointClass::kDiscard:
        break;
    }
  }
  ground_base.width = ground_base.size();
  ground_base.height = 1;
  ground_base.is_dense = true;
  obstacle_base.width = obstacle_base.size();
  obstacle_base.height = 1;
  obstacle_base.is_dense = true;

  PCLPointCloud ground_world;
  PCLPointCloud obstacle_world;
  pcl_ros::transformPointCloud(ground_base, ground_world, base_to_world);
  pcl_ros::transformPointCloud(obstacle_base, obstacle_world, base_to_world);

  const auto & origin = sensor_to_world.transform.translation;
  insertScan(
    tf2::Vector3(origin.x, origin.y, origin.z),
    ground_world, obstacle_world);
  publishAll(cloud->header.stamp);

  ++scan_count_;
  if (scan_count_ % 100 == 0) {
    RCLCPP_INFO(
      get_logger(), "Calibrated mapping input: %zu ground and %zu obstacle points.",
      ground_world.size(), obstacle_world.size());
  }
}

void CalibratedOctomapServer::insertScan(
  const tf2::Vector3 & sensor_origin_tf,
  const PCLPointCloud & ground,
  const PCLPointCloud & nonground)
{
  const auto sensor_origin = octomap::pointTfToOctomap(sensor_origin_tf);
  if (!octree_->coordToKeyChecked(sensor_origin, update_bbox_min_) ||
    !octree_->coordToKeyChecked(sensor_origin, update_bbox_max_))
  {
    RCLCPP_ERROR_STREAM(get_logger(), "Could not generate a key for origin " << sensor_origin);
    return;
  }

  octomap::KeySet free_cells;
  octomap::KeySet occupied_cells;
  octomap::KeySet obstacle_candidates;

  for (const auto & sample : ground) {
    octomap::point3d endpoint(sample.x, sample.y, sample.z);
    if (max_range_ > 0.0 && (endpoint - sensor_origin).norm() > max_range_) {
      endpoint = sensor_origin + (endpoint - sensor_origin).normalized() * max_range_;
    }

    if (octree_->computeRayKeys(sensor_origin, endpoint, key_ray_)) {
      free_cells.insert(key_ray_.begin(), key_ray_.end());
    }

    octomap::OcTreeKey endpoint_key;
    if (octree_->coordToKeyChecked(endpoint, endpoint_key)) {
      // Stock OctoMap clears the ray but leaves a ground endpoint unknown.
      // The calibrated floor measurement establishes that endpoint as free.
      free_cells.insert(endpoint_key);
      updateMinKey(endpoint_key, update_bbox_min_);
      updateMaxKey(endpoint_key, update_bbox_max_);
    }
  }

  for (const auto & sample : nonground) {
    const octomap::point3d measured_endpoint(sample.x, sample.y, sample.z);
    if (max_range_ < 0.0 || (measured_endpoint - sensor_origin).norm() <= max_range_) {
      if (octree_->computeRayKeys(sensor_origin, measured_endpoint, key_ray_)) {
        free_cells.insert(key_ray_.begin(), key_ray_.end());
      }

      octomap::OcTreeKey endpoint_key;
      if (octree_->coordToKeyChecked(measured_endpoint, endpoint_key)) {
        obstacle_candidates.insert(endpoint_key);
        updateMinKey(endpoint_key, update_bbox_min_);
        updateMaxKey(endpoint_key, update_bbox_max_);
      }
    } else {
      const auto endpoint = sensor_origin +
        (measured_endpoint - sensor_origin).normalized() * max_range_;
      if (octree_->computeRayKeys(sensor_origin, endpoint, key_ray_)) {
        free_cells.insert(key_ray_.begin(), key_ray_.end());
      }

      octomap::OcTreeKey endpoint_key;
      if (octree_->coordToKeyChecked(endpoint, endpoint_key)) {
        free_cells.insert(endpoint_key);
        updateMinKey(endpoint_key, update_bbox_min_);
        updateMaxKey(endpoint_key, update_bbox_max_);
      }
    }
  }

  for (const auto & key : obstacle_candidates) {
    const bool confirmed_from_previous = hasNeighbor(key, previous_obstacle_candidates_);
    if (obstacle_confirmation_scans_ == 1 || confirmed_from_previous) {
      occupied_cells.insert(key);
    }
  }
  previous_obstacle_candidates_ = obstacle_candidates;

  for (const auto & key : free_cells) {
    if (occupied_cells.find(key) == occupied_cells.end()) {
      octree_->updateNode(key, false);
    }
  }
  for (const auto & key : occupied_cells) {
    octree_->updateNode(key, true);
  }

  if (compress_map_) {
    octree_->prune();
  }
}

}  // namespace ultraviolet_odin1_nav
