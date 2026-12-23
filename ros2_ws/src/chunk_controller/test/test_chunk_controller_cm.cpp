// End to end inside ros2_control: controller manager + mock hardware at 1 kHz, a chunk published
// on ~/chunk, and the joint state read back through joint_state_broadcaster.
#include <gmock/gmock.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>

#include "controller_manager/controller_manager.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

using namespace std::chrono_literals;

namespace {

const char* kUrdf = R"(
<robot name="two_joints">
  <link name="base"/><link name="l1"/><link name="l2"/>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="10" velocity="3"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/>
    <axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="10" velocity="3"/></joint>
  <ros2_control name="mock" type="system">
    <hardware><plugin>mock_components/GenericSystem</plugin></hardware>
    <joint name="j1"><command_interface name="position"/>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface></joint>
    <joint name="j2"><command_interface name="position"/>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface></joint>
  </ros2_control>
</robot>)";

}  // namespace

TEST(ChunkControllerInControllerManager, ExecutesAPublishedChunk) {
  rclcpp::init(0, nullptr);
  auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  auto cm = std::make_shared<controller_manager::ControllerManager>(executor, kUrdf, true, "cm");
  executor->add_node(cm);

  auto jsb = cm->load_controller("jsb", "joint_state_broadcaster/JointStateBroadcaster");
  auto chunk = cm->load_controller("chunk_controller", "chunk_controller/ChunkController");
  ASSERT_NE(jsb, nullptr);
  ASSERT_NE(chunk, nullptr);
  chunk->get_node()->set_parameter(
      rclcpp::Parameter("joints", std::vector<std::string>{"j1", "j2"}));
  chunk->get_node()->set_parameter(rclcpp::Parameter("strategy", "latency_skip"));
  ASSERT_EQ(cm->configure_controller("jsb"), controller_interface::return_type::OK);
  ASSERT_EQ(cm->configure_controller("chunk_controller"), controller_interface::return_type::OK);

  // Real-time loop at 1 kHz, as ros2_control_node runs it.
  std::atomic<bool> run{true};
  std::thread loop([&] {
    const rclcpp::Duration period(0, 1'000'000);
    while (run) {
      const auto now = cm->get_clock()->now();
      cm->read(now, period);
      cm->update(now, period);
      cm->write(now, period);
      std::this_thread::sleep_for(1ms);
    }
  });
  std::thread spin([&] { executor->spin(); });

  ASSERT_EQ(cm->switch_controller({"jsb", "chunk_controller"}, {},
                                  controller_manager_msgs::srv::SwitchController::Request::STRICT,
                                  true, rclcpp::Duration(5, 0)),
            controller_interface::return_type::OK);

  auto node = std::make_shared<rclcpp::Node>("test_client");
  std::atomic<double> j1{-1.0}, j2{-1.0};
  auto sub = node->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [&](const sensor_msgs::msg::JointState& msg) {
        for (std::size_t i = 0; i < msg.name.size(); ++i) {
          if (msg.name[i] == "j1") j1 = msg.position[i];
          if (msg.name[i] == "j2") j2 = msg.position[i];
        }
      });
  auto pub =
      node->create_publisher<trajectory_msgs::msg::JointTrajectory>("/chunk_controller/chunk", 10);
  executor->add_node(node);

  // Wait until the subscription is matched, then send a chunk that holds j1 = 0.3, j2 = -0.2.
  for (int i = 0; i < 200 && pub->get_subscription_count() == 0; ++i)
    std::this_thread::sleep_for(10ms);
  trajectory_msgs::msg::JointTrajectory msg;
  msg.header.stamp = cm->get_clock()->now();
  msg.joint_names = {"j2", "j1"};
  for (int i = 0; i < 50; ++i) {
    trajectory_msgs::msg::JointTrajectoryPoint p;
    p.time_from_start = rclcpp::Duration(0, static_cast<std::uint32_t>(i) * 100'000'000u);
    p.positions = {-0.2, 0.3};
    msg.points.push_back(p);
  }
  pub->publish(msg);

  bool reached = false;
  for (int i = 0; i < 300 && !reached; ++i) {
    std::this_thread::sleep_for(10ms);
    reached = std::abs(j1 - 0.3) < 1e-6 && std::abs(j2 + 0.2) < 1e-6;
  }
  EXPECT_TRUE(reached) << "j1 = " << j1 << ", j2 = " << j2;

  run = false;
  executor->cancel();
  loop.join();
  spin.join();
  rclcpp::shutdown();
}
