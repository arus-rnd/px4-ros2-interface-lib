/****************************************************************************
 * Copyright (c) 2024 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#pragma once
#include <memory>
#include <optional>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/control/setpoint_types/multicopter/goto.hpp>
#include <px4_ros2/mission/mission.hpp>
#include <px4_ros2/mission/trajectory/trajectory_executor.hpp>
#include <px4_ros2/odometry/attitude.hpp>
#include <px4_ros2/odometry/global_position.hpp>
#include <px4_ros2/odometry/local_position.hpp>
#include <rclcpp/rclcpp.hpp>

/** \ingroup mission_multicopter
 *  @{
 */

namespace px4_ros2::multicopter {
/**
 * @brief Trajectory executor using goto setpoints for both local and global waypoints. Extended
 * from the default PX4 implementation
 * @ingroup mission_multicopter
 *
 * Local waypoints are shifted by TrajectoryConfig::local_frame_offset() to correct for EKF2 resets.
 */
class WaypointTrajectoryExecutor : public TrajectoryExecutorInterface {
 public:
  /**
   * The mode requires local position: if it becomes invalid, PX4's configured failsafe takes
   * over. Global position is optional, since GNSS can be spotty when near walls.
   *
   * If a global waypoint is reached without a valid global position fails the trajectory
   * with FailureReason::PositionInvalid, which aborts the mission.
   */
  explicit WaypointTrajectoryExecutor(ModeBase& mode, float acceptance_radius = 2.0f);

  ~WaypointTrajectoryExecutor() override = default;

  bool navigationItemTypeSupported(NavigationItemType type) override;
  bool frameSupported(MissionFrame frame) override;

  void runTrajectory(const TrajectoryConfig& config) override;
  void updateSetpoint() override;

 protected:
  void fail(FailureReason reason);

 private:
  float horizontalDistance(const Waypoint& waypoint) const;
  float headingToPosition(const Waypoint& waypoint) const;

  void continueNextItem();
  bool positionReached(const Waypoint& waypoint, float acceptance_radius) const;
  bool headingReached(float target_heading_rad) const;

  TrajectoryConfig _current_trajectory;
  const float _acceptance_radius;
  std::shared_ptr<OdometryGlobalPosition> _vehicle_global_position;
  std::shared_ptr<OdometryLocalPosition> _vehicle_local_position;
  std::shared_ptr<OdometryAttitude> _vehicle_attitude;
  std::shared_ptr<MulticopterGotoGlobalSetpointType> _setpoint_global;
  std::shared_ptr<MulticopterGotoSetpointType> _setpoint_local;
  std::optional<int> _current_index;
  rclcpp::Node& _node;
};

}  // namespace px4_ros2::multicopter
/** @}*/
