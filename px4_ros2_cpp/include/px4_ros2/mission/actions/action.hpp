/****************************************************************************
 * Copyright (c) 2024 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#pragma once
#include <functional>
#include <memory>
#include <px4_ros2/mission/mission.hpp>
#include <string>
#include <vector>

namespace px4_ros2 {
/** \ingroup mission
 *  @{
 */

class ActionHandler;

/**
 * @brief Interface class for an action
 * @ingroup mission
 */
class ActionInterface {
 public:
  virtual ~ActionInterface() = default;

  virtual std::string name() const = 0;

  virtual bool canRun(const ActionArguments& arguments, std::vector<std::string>& errors)
  {
    return true;
  }

  /**
   * If this returns true, trajectory navigation stops the vehicle at the previous waypoint.
   */
  virtual bool shouldStopAtWaypoint(const ActionArguments& arguments) { return true; }

  /**
   * If the action includes a landing with disarming sequence, this method can be used to return
   * true, so that when activating the mission again, the action is directly called (w/o doing the
   * mission takeoff first)
   * @return true if the action can be resumed from landed state
   */
  virtual bool supportsResumeFromLanded() { return false; }

  /**
   * @brief Run the action
   *
   * @param handler handler to run modes, other actions and trajectories
   * @param arguments arguments from the mission item, or from the calling action
   * @param on_completed call when the action completed successfully
   * @param on_failure call when the action failed, with the reason. Either the calling action's
   * failure handler, or aborts the mission. Pass it on to runMode(), runAction() and
   * runTrajectory() to forward failures, or handle them yourself if they are mitigable. Only mitigable failures
   * (failureReasonIsMitigable(): StaleAnchor, ActionFailed, ModeFailure) reach a failure handler;
   * all others abort the mission directly.
   *
   * @note A failing action must stop its own timers and continuous state (e.g. ActionStateKeeper)
   * before calling on_failure. A failure that is handled by the caller does not deactivate actions
   * or invalidate the ActionHandler, so anything left running keeps running. Only an unhandled
   * failure ends in an abort, which deactivates all actions.
   */
  virtual void run(const std::shared_ptr<ActionHandler>& handler, const ActionArguments& arguments,
                   const std::function<void()>& on_completed,
                   const FailureCallback& on_failure) = 0;

  /**
   * This is called when the mission gets deactivated, i.e., the user switches to a different mode,
   * or the mission finished. It can be used to disable continuous actions.
   */
  virtual void deactivate() {}
};

/** @}*/
} /* namespace px4_ros2 */
