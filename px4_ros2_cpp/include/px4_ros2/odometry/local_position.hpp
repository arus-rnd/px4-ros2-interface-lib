/****************************************************************************
 * Copyright (c) 2023 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#pragma once

#include <Eigen/Eigen>
#include <cstdint>
#include <optional>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_ros2/common/context.hpp>
#include <px4_ros2/utils/subscription.hpp>

namespace px4_ros2 {
/** \ingroup odometry
 *  @{
 */

/**
 * @brief Snapshot of the local frame at one point in time, used to correct local coordinates for
 * EKF2 resets that happen afterwards
 */
struct LocalFrameAnchor {
  Eigen::Vector3f offset{Eigen::Vector3f::Zero()};  ///< running total of reset deltas at that time
  uint32_t epoch{0};  ///< incremented every time a message invalidates the previous anchor
  uint64_t nonce{0};  ///< random per instance, invalidates anchors across restarts
};

/**
 * @brief Provides access to the vehicle's local position estimate
 */
class OdometryLocalPosition : public Subscription<px4_msgs::msg::VehicleLocalPosition> {
 public:
  /**
   * setting local_position_is_optional to true allows to create a mode that uses local position
   * data but doesn't necessarly require local position to be available (for instance if the mode
   * reads altitude data from vehicle_local_position). Reading XY position without a correct source
   * of positional data is not recommended
   */
  explicit OdometryLocalPosition(Context& context, bool local_position_is_optional = false);

  bool positionXYValid() const { return lastValid() && last().xy_valid; }

  bool positionZValid() const { return lastValid() && last().z_valid; }

  Eigen::Vector3f positionNed() const
  {
    const px4_msgs::msg::VehicleLocalPosition& pos = last();
    return {pos.x, pos.y, pos.z};
  }

  bool velocityXYValid() const { return lastValid() && last().v_xy_valid; }

  bool velocityZValid() const { return lastValid() && last().v_z_valid; }
  Eigen::Vector3f velocityNed() const
  {
    const px4_msgs::msg::VehicleLocalPosition& pos = last();
    return {pos.vx, pos.vy, pos.vz};
  }

  Eigen::Vector3f accelerationNed() const
  {
    const px4_msgs::msg::VehicleLocalPosition& pos = last();
    return {pos.ax, pos.ay, pos.az};
  }

  /**
   * @brief Get the vehicle's heading relative to NED earth-fixed frame.
   *
   * @return The vehicle's yaw in radians within [-pi, pi] using extrinsic RPY order
   */
  float heading() const
  {
    const px4_msgs::msg::VehicleLocalPosition& pos = last();
    return pos.heading;
  }

  float distanceGround() const
  {
    const px4_msgs::msg::VehicleLocalPosition& pos = last();
    return pos.dist_bottom;
  }

  /**
   * @brief Get an anchor for the local frame as it is now
   *
   * Local coordinates computed now can later be corrected for EKF2 resets with
   * offsetSince(anchor).
   */
  LocalFrameAnchor anchor() const { return {_reset_offset, _epoch, _nonce}; }

  /**
   * @brief Shift of the local frame due to EKF2 resets since the anchor was taken
   *
   * Add the result to local coordinates computed at the anchor's time to get the same physical
   * position in the current local frame.
   *
   * @return std::nullopt if the anchor is stale (a reset was missed, it comes from another instance
   * or process, or no local position message was received yet)
   */
  std::optional<Eigen::Vector3f> offsetSince(const LocalFrameAnchor& anchor) const;

 private:
  void updateResetOffset(const px4_msgs::msg::VehicleLocalPosition& pos);

  Eigen::Vector3f _reset_offset{Eigen::Vector3f::Zero()};  ///< running total of reset deltas
  uint32_t _epoch{0};     ///< incremented on the first message and on any missed reset
  const uint64_t _nonce;  ///< random per instance, invalidates anchors across restarts
  uint8_t _xy_reset_counter{0};
  uint8_t _z_reset_counter{0};
};

/** @}*/
} /* namespace px4_ros2 */
