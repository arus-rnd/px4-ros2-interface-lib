#include <memory>
#include <px4_ros2/mission/trajectory/multicopter/waypoint_trajectory_executor.hpp>
#include <utility>

#include "mission_execution.hpp"

class WaypointTrajectoryExecutor : public MissionExecutionTester {
 public:
  WaypointTrajectoryExecutor() : MissionExecutionTester() {}
  ~WaypointTrajectoryExecutor() override = default;

  void SetUp() override { MissionExecutionTester::SetUp(); }
};

class WaypointActionTest : public px4_ros2::ActionInterface {
 public:
  explicit WaypointActionTest(px4_ros2::ModeBase& mode, std::shared_ptr<px4_ros2::Mission> mission,
                              std::function<void(WaypointActionTest&)> body)
      : _mission(std::move(mission)), _body(std::move(body))
  {
  }

  std::string name() const override { return "waypointAction"; }
  void run(const std::shared_ptr<px4_ros2::ActionHandler>& handler,
           const px4_ros2::ActionArguments& arguments, const std::function<void()>& on_completed,
           const px4_ros2::FailureCallback& on_failure) override
  {
    _anchor = handler->localFrameAnchor();
    _body(*this);
    handler->runTrajectory(_mission, on_completed, on_failure, false, _anchor);
  }

  void setAnchorEpoch(int epoch) { _anchor->epoch = epoch; }
  void setAnchorNonce(int nonce) { _anchor->nonce = nonce; }
  void resetAnchor() { _anchor.reset(); }

 private:
  std::shared_ptr<px4_ros2::Mission> _mission;
  std::function<void(WaypointActionTest&)> _body;
  std::optional<px4_ros2::LocalFrameAnchor> _anchor;
};

static TestResult runTrajectoryMission(
    const std::shared_ptr<rclcpp::Node>& node, const std::shared_ptr<FakeAutopilot>& fake_autopilot,
    const px4_ros2::Waypoint& waypoint, bool with_local_position = false,
    const std::function<void(WaypointActionTest&)>& injected_body_function =
        [](WaypointActionTest&) {})
{
  TestResult result;
  auto trajectory = std::make_shared<px4_ros2::Mission>(px4_ros2::Mission({waypoint}));
  const px4_ros2::Mission mission(
      {px4_ros2::ActionItem("takeoff"), px4_ros2::ActionItem("failureParent")});

  auto mission_executor = std::make_unique<MissionExecutorTest>(
      "my mission",
      px4_ros2::MissionExecutor::Configuration()
          .addCustomAction<WaypointActionTest>(trajectory, injected_body_function)
          .addCustomAction<ParentAction>("waypointAction", result.handled_reason)
          .addCustomAction<OnFailureRecorderTest>(result.abort_reason),
      *node, fake_autopilot);

  // Publish after the executor exists, otherwise there is no subscriber and the message is lost
  if (with_local_position) {
    fake_autopilot->publishEkfReset(1, 1, Eigen::Vector3f::Zero());
  }

  EXPECT_TRUE(mission_executor->doRegister());
  mission_executor->setMission(mission);
  mission_executor->onCompleted([&result] { result.completed = true; });
  mission_executor->setModeAndArm(mission_executor->modeId());

  EXPECT_TRUE(
      waitFor(node, [&result] { return result.completed || !result.abort_reason.empty(); }));
  return result;
}

TEST_F(WaypointTrajectoryExecutor, globalTrajectoryAbortsWithNoLocalPosition)
{
  // WITH: NO Local Position message
  const auto result = runTrajectoryMission(
      node, fake_autopilot, px4_ros2::Waypoint({0, 0, 500}, px4_ros2::MissionFrame::Global));

  // THEN: Mission should fail
  EXPECT_FALSE(result.completed);
  EXPECT_EQ(result.abort_reason,
            px4_ros2::failureReasonStr(px4_ros2::FailureReason::PositionInvalid));
}

TEST_F(WaypointTrajectoryExecutor, localTrajectoryAbortsWithNoLocalPosition)
{
  // WITH: NO Local Position message
  const auto result = runTrajectoryMission(
      node, fake_autopilot, px4_ros2::Waypoint({0, 0, 10}, px4_ros2::MissionFrame::Local));

  // THEN: Mission should fail
  EXPECT_FALSE(result.completed);
  EXPECT_EQ(result.abort_reason,
            px4_ros2::failureReasonStr(px4_ros2::FailureReason::PositionInvalid));
}

TEST_F(WaypointTrajectoryExecutor, localTrajectoryFailsOnStaleAnchor)
{
  // WITH: Stale anchor
  const auto result = runTrajectoryMission(
      node, fake_autopilot, px4_ros2::Waypoint({0, 0, 10}, px4_ros2::MissionFrame::Local),
      /*with_local_position=*/true,  // Otherwise this fails with PositionInvalid
      [](WaypointActionTest& action) {
        action.setAnchorEpoch(10);  // Should fail with stale anchor
      });

  // THEN: Mission should pass failure to parent which completed the mission
  EXPECT_TRUE(result.completed);
  EXPECT_EQ(result.handled_reason, px4_ros2::FailureReason::StaleAnchor);
}

TEST_F(WaypointTrajectoryExecutor, localTrajectoryAbortsWithNoAnchor)
{
  // WITH: No anchor
  const auto result = runTrajectoryMission(
      node, fake_autopilot, px4_ros2::Waypoint({0, 0, 10}, px4_ros2::MissionFrame::Local),
      /*with_local_position=*/true,  // Otherwise this fails with PositionInvalid
      [](WaypointActionTest& action) {
        action.resetAnchor();  // Should fail with no anchor
      });

  // THEN: Mission aborts with TrajectoryFailure
  EXPECT_FALSE(result.completed);
  EXPECT_EQ(result.abort_reason,
            px4_ros2::failureReasonStr(px4_ros2::FailureReason::TrajectoryFailure));
}
