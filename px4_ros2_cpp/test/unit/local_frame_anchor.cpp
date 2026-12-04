/****************************************************************************
 * Copyright (c) 2025 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include <gtest/gtest.h>

#include <limits>
#include <px4_ros2/mission/mission.hpp>
#include <px4_ros2/odometry/local_position.hpp>
#include <px4_ros2/third_party/nlohmann/json.hpp>
#include <px4_ros2/utils/message_version.hpp>
#include <rclcpp/rclcpp.hpp>
#include <thread>

using namespace std::chrono_literals;

class LocalFrameAnchorTest : public testing::Test {
 protected:
  void SetUp() override
  {
    _node = std::make_shared<rclcpp::Node>("local_frame_anchor_test_node");
    _executor.add_node(_node);
    _context = std::make_unique<px4_ros2::Context>(*_node);
    _local_position = std::make_unique<px4_ros2::OdometryLocalPosition>(*_context);
    _local_position->onUpdate([this](const auto&) { ++_num_received; });
    _pub = _node->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "fmu/out/vehicle_local_position" +
            px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleLocalPosition>(),
        rclcpp::QoS(10).best_effort());
  }

  /// Publish a message with the given reset counters and deltas, and wait until it is received
  void publish(uint8_t xy_counter, uint8_t z_counter,
               const Eigen::Vector3f& delta = Eigen::Vector3f::Zero())
  {
    px4_msgs::msg::VehicleLocalPosition msg;
    msg.xy_reset_counter = xy_counter;
    msg.z_reset_counter = z_counter;
    msg.delta_xy = {delta.x(), delta.y()};
    msg.delta_z = delta.z();
    const int expected = _num_received + 1;
    const auto start = _node->get_clock()->now();
    // Republish until received, as the subscription might not be matched yet
    while (_num_received < expected && _node->get_clock()->now() - start < 3s) {
      if (_num_received < expected) {
        _pub->publish(msg);
      }
      _executor.spin_some(10ms);
    }
    ASSERT_EQ(_num_received, expected) << "message not received";
  }

  std::shared_ptr<rclcpp::Node> _node;
  rclcpp::executors::SingleThreadedExecutor _executor;
  std::unique_ptr<px4_ros2::Context> _context;
  std::unique_ptr<px4_ros2::OdometryLocalPosition> _local_position;
  rclcpp::Publisher<px4_msgs::msg::VehicleLocalPosition>::SharedPtr _pub;
  int _num_received{0};
};

TEST_F(LocalFrameAnchorTest, ResetsShiftTheFrame)
{
  uint8_t xy_counter = 5;
  uint8_t z_counter = 3;

  // No message yet: nothing can be shifted
  EXPECT_FALSE(_local_position->offsetSince(_local_position->anchor()));

  // First message: earlier resets (and its delta) are already part of the frame
  const Eigen::Vector3f delta_before_start{10.f, 10.f, 10.f};
  publish(xy_counter, z_counter, delta_before_start);
  const auto anchor = _local_position->anchor();
  ASSERT_TRUE(_local_position->offsetSince(anchor));
  EXPECT_TRUE(_local_position->offsetSince(anchor)->isZero());

  // One xy and one z reset
  const Eigen::Vector3f reset_delta{1.f, 2.f, 0.5f};
  publish(++xy_counter, ++z_counter, reset_delta);
  auto offset = _local_position->offsetSince(anchor);
  ASSERT_TRUE(offset);
  EXPECT_TRUE(offset->isApprox(reset_delta));

  // Without a reset (same counters), the deltas in the message are ignored
  const Eigen::Vector3f stale_delta{7.f, 7.f, 7.f};
  publish(xy_counter, z_counter, stale_delta);
  offset = _local_position->offsetSince(anchor);
  ASSERT_TRUE(offset);
  EXPECT_TRUE(offset->isApprox(reset_delta));

  // An anchor taken now only sees later resets
  const auto later_anchor = _local_position->anchor();
  const Eigen::Vector3f xy_reset_delta{-1.f, 0.f, 0.f};
  publish(++xy_counter, z_counter, xy_reset_delta);
  offset = _local_position->offsetSince(later_anchor);
  ASSERT_TRUE(offset);
  EXPECT_TRUE(offset->isApprox(xy_reset_delta));
}

TEST_F(LocalFrameAnchorTest, CounterWrapAroundIsOneReset)
{
  uint8_t xy_counter = std::numeric_limits<uint8_t>::max();
  uint8_t z_counter = std::numeric_limits<uint8_t>::max();
  publish(xy_counter, z_counter);
  const auto anchor = _local_position->anchor();

  const Eigen::Vector3f reset_delta{1.f, 0.f, 2.f};
  publish(++xy_counter, ++z_counter, reset_delta);  // both wrap to 0
  const auto offset = _local_position->offsetSince(anchor);
  ASSERT_TRUE(offset);
  EXPECT_TRUE(offset->isApprox(reset_delta));
}

TEST_F(LocalFrameAnchorTest, MissedResetInvalidatesOlderAnchors)
{
  uint8_t xy_counter = 1;
  const uint8_t z_counter = 1;
  publish(xy_counter, z_counter);
  const auto anchor = _local_position->anchor();

  // Two xy resets in one update: the first delta is lost
  xy_counter += 2;
  publish(xy_counter, z_counter, {1.f, 1.f, 0.f});
  EXPECT_FALSE(_local_position->offsetSince(anchor));

  // Anchors taken after the miss are fine
  const auto new_anchor = _local_position->anchor();
  publish(++xy_counter, z_counter, {1.f, 0.f, 0.f});
  ASSERT_TRUE(_local_position->offsetSince(new_anchor));
  EXPECT_TRUE(_local_position->offsetSince(new_anchor)->isApprox(Eigen::Vector3f{1.f, 0.f, 0.f}));
}

TEST_F(LocalFrameAnchorTest, AnchorFromOtherInstanceIsStale)
{
  publish(1, 1);
  px4_ros2::OdometryLocalPosition other(*_context);
  auto anchor = other.anchor();
  anchor.epoch = _local_position->anchor().epoch;  // only the nonce differs
  EXPECT_FALSE(_local_position->offsetSince(anchor));
}

TEST_F(LocalFrameAnchorTest, JsonRoundTripThroughActionArguments)
{
  uint8_t xy_counter = 1;
  const uint8_t z_counter = 1;
  publish(xy_counter, z_counter);
  publish(++xy_counter, z_counter, {1.5f, -2.f, 0.f});
  const auto anchor = _local_position->anchor();

  nlohmann::json j;
  j["anchor"] = anchor;
  EXPECT_TRUE(j["anchor"]["nonce"].is_string());
  const auto parsed = px4_ros2::ActionArguments(j).at<px4_ros2::LocalFrameAnchor>("anchor");

  EXPECT_EQ(parsed.nonce, anchor.nonce);
  EXPECT_EQ(parsed.epoch, anchor.epoch);
  EXPECT_TRUE(parsed.offset.isApprox(anchor.offset));
  ASSERT_TRUE(_local_position->offsetSince(parsed));
}

TEST_F(LocalFrameAnchorTest, LocalWaypointPassedBetweenActions)
{
  uint8_t xy_counter = 1;
  const uint8_t z_counter = 1;
  publish(xy_counter, z_counter);
  const px4_ros2::Waypoint waypoint({1, 2, -3}, px4_ros2::MissionFrame::Local);
  nlohmann::json j;
  j["waypoint"] = waypoint;
  j["anchor"] = _local_position->anchor();

  // A reset between sending and running the waypoint
  const Eigen::Vector3f reset_delta{0.5f, 0.f, 0.f};
  publish(++xy_counter, z_counter, reset_delta);

  const px4_ros2::ActionArguments arguments(j);
  const auto parsed = arguments.at<px4_ros2::Waypoint>("waypoint");
  const auto offset =
      _local_position->offsetSince(arguments.at<px4_ros2::LocalFrameAnchor>("anchor"));

  ASSERT_TRUE(offset);
  EXPECT_TRUE(offset->isApprox(reset_delta));
  EXPECT_TRUE(waypoint.coordinate.isApprox(parsed.coordinate));
}
