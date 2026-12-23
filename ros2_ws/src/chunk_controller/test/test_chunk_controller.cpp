#include <gmock/gmock.h>

#include <cmath>
#include <limits>

#include "chunk_controller/conversion.hpp"

using chunk_controller::to_chunk;
using trajectory_msgs::msg::JointTrajectory;

namespace {

JointTrajectory make_msg(std::size_t points, std::int64_t step_ns) {
  JointTrajectory msg;
  msg.header.stamp.sec = 10;
  msg.header.stamp.nanosec = 500'000'000;
  msg.joint_names = {"b", "a"};  // deliberately not in controller order
  for (std::size_t i = 0; i < points; ++i) {
    trajectory_msgs::msg::JointTrajectoryPoint p;
    const std::int64_t t = static_cast<std::int64_t>(i) * step_ns;
    p.time_from_start.sec = static_cast<std::int32_t>(t / 1'000'000'000);
    p.time_from_start.nanosec = static_cast<std::uint32_t>(t % 1'000'000'000);
    p.positions = {100.0 + static_cast<double>(i), static_cast<double>(i)};  // b, a
    msg.points.push_back(p);
  }
  return msg;
}

}  // namespace

TEST(Conversion, ReordersJointsAndKeepsTheObservationStamp) {
  chunk_core::ActionChunk c;
  std::string err;
  ASSERT_TRUE(to_chunk(make_msg(50, 33'333'333), {"a", "b"}, c, err)) << err;
  EXPECT_EQ(c.t0_ns, 10'500'000'000);
  EXPECT_EQ(c.step_ns, 33'333'333);
  EXPECT_EQ(c.steps, 50u);
  EXPECT_EQ(c.joints, 2u);
  EXPECT_DOUBLE_EQ(c.actions[7][0], 7.0);    // a
  EXPECT_DOUBLE_EQ(c.actions[7][1], 107.0);  // b
}

TEST(Conversion, TruncatesLongChunks) {
  chunk_core::ActionChunk c;
  std::string err;
  ASSERT_TRUE(to_chunk(make_msg(150, 10'000'000), {"a", "b"}, c, err)) << err;
  EXPECT_EQ(c.steps, chunk_core::kMaxSteps);
}

TEST(Conversion, RejectsBadChunks) {
  chunk_core::ActionChunk c;
  std::string err;
  EXPECT_FALSE(to_chunk(make_msg(1, 10'000'000), {"a", "b"}, c, err));
  EXPECT_FALSE(to_chunk(make_msg(10, 10'000'000), {"a", "c"}, c, err));
  EXPECT_THAT(err, testing::HasSubstr("'c'"));
  auto uneven = make_msg(10, 10'000'000);
  uneven.points[5].time_from_start.nanosec += 5000;  // 5 us off
  EXPECT_FALSE(to_chunk(uneven, {"a", "b"}, c, err));
  auto nan = make_msg(10, 10'000'000);
  nan.points[3].positions[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(to_chunk(nan, {"a", "b"}, c, err));
}
