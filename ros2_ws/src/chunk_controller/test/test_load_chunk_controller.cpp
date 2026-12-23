#include <gmock/gmock.h>

#include <memory>

#include "controller_manager/controller_manager.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

TEST(TestLoadChunkController, LoadsThroughPluginlib) {
  rclcpp::init(0, nullptr);
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  controller_manager::ControllerManager cm(executor, ros2_control_test_assets::minimal_robot_urdf,
                                           true, "test_controller_manager");
  EXPECT_NE(cm.load_controller("test_chunk_controller", "chunk_controller/ChunkController"),
            nullptr);
  rclcpp::shutdown();
}
