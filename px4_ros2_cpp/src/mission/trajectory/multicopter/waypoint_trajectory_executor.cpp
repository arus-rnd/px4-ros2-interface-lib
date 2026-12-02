/****************************************************************************
 * Copyright (c) 2024 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include <px4_ros2/mission/trajectory/multicopter/waypoint_trajectory_executor.hpp>

#include "px4_ros2/mission/mission.hpp"

using namespace px4_ros2::literals;  // NOLINT

namespace px4_ros2::multicopter {
WaypointTrajectoryExecutor::WaypointTrajectoryExecutor(ModeBase& mode, float acceptance_radius,
                                                       bool global_position_is_optional,
                                                       bool local_position_is_optional)
    : _acceptance_radius(acceptance_radius), _node(mode.node())
{
  // clang-format off
  _setpoint_glob = std::make_shared<MulticopterGotoGlobalSetpointType>(mode, global_position_is_optional);
  _setpoint_local = std::make_shared<MulticopterGotoSetpointType>(mode);
  _vehicle_global_position = std::make_shared<OdometryGlobalPosition>(mode, global_position_is_optional);
  _vehicle_local_position = std::make_shared<OdometryLocalPosition>(mode, local_position_is_optional);
  _vehicle_attitude = std::make_shared<OdometryAttitude>(mode);
  // clang-format on
}

bool WaypointTrajectoryExecutor::navigationItemTypeSupported(NavigationItemType type)
{
  return type == NavigationItemType::Waypoint;
}

bool WaypointTrajectoryExecutor::frameSupported(MissionFrame frame)
{
  return frame == MissionFrame::Global || frame == MissionFrame::Local;
}

void WaypointTrajectoryExecutor::runTrajectory(const TrajectoryConfig& config)
{
  _current_trajectory = config;
  _current_index = config.start_index;
  _ekf_reset_delta.setZero();

  _vehicle_local_position->setXyEkfResetCallback([this](const Eigen::Vector2f& xy_reset_delta) {
    this->_ekf_reset_delta.head<2>() += xy_reset_delta;
  });

  _vehicle_local_position->setZEkfResetCallback(
      [this](float z_reset_delta) { this->_ekf_reset_delta.z() += z_reset_delta; });
}

void WaypointTrajectoryExecutor::updateSetpoint()
{
  if (!_current_index) {
    return;
  }
  const auto* navigation_item =
      std::get_if<NavigationItem>(&_current_trajectory.trajectory->items()[*_current_index]);
  if (!navigation_item) {
    // Not expected to happen
    continueNextItem();
    return;
  }

  const auto& waypoint = std::get<Waypoint>(navigation_item->data);

  if ((waypoint.frame == MissionFrame::Global && !_vehicle_global_position->positionValid()) ||
      (waypoint.frame == MissionFrame::Local && !(_vehicle_local_position->positionXYValid() &&
                                                  _vehicle_local_position->positionZValid()))) {
    RCLCPP_ERROR(_node.get_logger(), "Position not valid, aborting");
    _current_trajectory.on_failure();
    return;
  }

  // EKF resets only shift the local frame, global waypoints stay as they are
  Waypoint waypoint_shifted = waypoint;
  if (waypoint.frame == MissionFrame::Local) {
    waypoint_shifted.coordinate += _ekf_reset_delta.cast<double>();
  }

  std::optional<float> heading_target_rad{};

  if (horizontalDistance(waypoint_shifted) > 0.1f) {
    // Stop caring about heading when the arctangent becomes undefined
    heading_target_rad = headingToPosition(waypoint_shifted);
  }

  const auto& options = _current_trajectory.options;

  if (waypoint_shifted.frame == MissionFrame::Global) {
    _setpoint_glob->update(waypoint_shifted.coordinate, heading_target_rad,
                           options.horizontal_velocity, options.vertical_velocity,
                           options.max_heading_rate);
  } else {
    _setpoint_local->update(waypoint_shifted.coordinate.cast<float>(), heading_target_rad,
                            options.horizontal_velocity, options.vertical_velocity,
                            options.max_heading_rate);
  }

  float acceptance_radius = _acceptance_radius;
  if (*_current_index == _current_trajectory.end_index && _current_trajectory.stop_at_last) {
    acceptance_radius /= 2.f;
  }

  if (positionReached(waypoint_shifted, acceptance_radius)) {
    continueNextItem();
  }
}

float WaypointTrajectoryExecutor::horizontalDistance(const Waypoint& waypoint) const
{
  if (waypoint.frame == MissionFrame::Global) {
    return horizontalDistanceToGlobalPosition(_vehicle_global_position->position(),
                                              waypoint.coordinate);
  }

  return (waypoint.coordinate.cast<float>() - _vehicle_local_position->positionNed())
      .head<2>()
      .norm();
}

float WaypointTrajectoryExecutor::headingToPosition(const Waypoint& waypoint) const
{
  if (waypoint.frame == MissionFrame::Global) {
    return headingToGlobalPosition(_vehicle_global_position->position(), waypoint.coordinate);
  }

  // atan2
  return wrapPi(atan2f(waypoint.coordinate.y() - _vehicle_local_position->positionNed().y(),
                       waypoint.coordinate.x() - _vehicle_local_position->positionNed().x()));
}

bool WaypointTrajectoryExecutor::positionReached(const Waypoint& waypoint,
                                                 float acceptance_radius) const
{
  if (waypoint.frame == MissionFrame::Global) {
    return distanceToGlobalPosition(_vehicle_global_position->position(), waypoint.coordinate) <
           acceptance_radius;
  }

  return (waypoint.coordinate.cast<float>() - _vehicle_local_position->positionNed()).norm() <
         acceptance_radius;
}

void WaypointTrajectoryExecutor::continueNextItem()
{
  const int index_reached = *_current_index;  // NOLINT(bugprone-unchecked-optional-access)
  _current_index = *_current_index + 1;       // NOLINT(bugprone-unchecked-optional-access)
  if (*_current_index > _current_trajectory.end_index) {
    _current_index.reset();
  }
  // Call the callback after updating the state (as it might set a new trajectory already)
  _current_trajectory.on_index_reached(index_reached);
}

bool WaypointTrajectoryExecutor::headingReached(float target_heading_rad) const
{
  static constexpr float kHeadingErrorThreshold = 7.0_deg;
  const float heading_error_wrapped = wrapPi(target_heading_rad - _vehicle_attitude->yaw());
  return fabsf(heading_error_wrapped) < kHeadingErrorThreshold;
}

}  // namespace px4_ros2::multicopter
