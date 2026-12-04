/****************************************************************************
 * Copyright (c) 2023 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include <cinttypes>
#include <px4_ros2/odometry/local_position.hpp>
#include <px4_ros2/utils/message_version.hpp>
#include <random>

namespace px4_ros2 {

OdometryLocalPosition::OdometryLocalPosition(Context& context, bool local_position_is_optional)
    : Subscription<px4_msgs::msg::VehicleLocalPosition>(
          context, "fmu/out/vehicle_local_position" +
                       px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleLocalPosition>()),
      _nonce((static_cast<uint64_t>(std::random_device{}()) << 32) | std::random_device{}())
{
  RequirementFlags requirements{};

  if (!local_position_is_optional) {
    requirements.local_position = true;
  }
  requirements.local_alt = true;
  context.setRequirement(requirements);

  onUpdate([this](const px4_msgs::msg::VehicleLocalPosition& pos) { updateResetOffset(pos); });
}

void OdometryLocalPosition::updateResetOffset(const px4_msgs::msg::VehicleLocalPosition& pos)
{
  if (_epoch == 0) {
    // First message: take the counters as they are, earlier resets are already in the frame
    _xy_reset_counter = pos.xy_reset_counter;
    _z_reset_counter = pos.z_reset_counter;
    _epoch = 1;
    return;
  }

  // counter wraps around at 255, uint8_t handles the wrapping
  const uint8_t xy_resets = pos.xy_reset_counter - _xy_reset_counter;
  const uint8_t z_resets = pos.z_reset_counter - _z_reset_counter;

  // delta_xy / delta_z only hold the latest reset, so earlier ones in a jump are lost
  if (xy_resets > 1 || z_resets > 1) {
    RCLCPP_WARN(_node.get_logger(),
                "Missed EKF2 reset (xy: %u, z: %u resets in one update), local anchors invalidated",
                xy_resets, z_resets);
    ++_epoch;
  }

  if (xy_resets > 0) {
    _reset_offset.head<2>() += Eigen::Vector2f(pos.delta_xy[0], pos.delta_xy[1]);
  }
  if (z_resets > 0) {
    _reset_offset.z() += pos.delta_z;
  }

  _xy_reset_counter = pos.xy_reset_counter;
  _z_reset_counter = pos.z_reset_counter;
}

std::optional<Eigen::Vector3f> OdometryLocalPosition::offsetSince(
    const LocalFrameAnchor& anchor) const
{
  if (_epoch == 0 || anchor.epoch != _epoch || anchor.nonce != _nonce) {
    RCLCPP_ERROR_THROTTLE(_node.get_logger(), *_node.get_clock(), 1000,
                          "Stale local frame anchor (epoch %u, nonce %016" PRIx64
                          "), current: epoch %u, nonce %016" PRIx64,
                          anchor.epoch, anchor.nonce, _epoch, _nonce);
    return std::nullopt;
  }
  return _reset_offset - anchor.offset;
}

}  // namespace px4_ros2
