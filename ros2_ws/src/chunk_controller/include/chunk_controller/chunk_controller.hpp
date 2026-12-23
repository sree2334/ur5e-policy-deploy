#pragma once

#include <memory>
#include <string>
#include <vector>

#include "chunk_core/executor.hpp"
#include "chunk_core/triple_buffer.hpp"
#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace chunk_controller {

// Executes VLA action chunks at the controller-manager rate (typically 1 kHz).
//
// Chunks arrive on ~/chunk from an inference node in another process. The subscription
// callback converts each one and hands it over through a wait-free triple buffer; update()
// takes the newest chunk, if any, and runs chunk_core's executor. update() does not lock or
// allocate.
class ChunkController : public controller_interface::ControllerInterface {
 public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::return_type update(const rclcpp::Time& time,
                                           const rclcpp::Duration& period) override;

 private:
  void on_chunk(const trajectory_msgs::msg::JointTrajectory& msg);

  std::vector<std::string> joints_;
  std::unique_ptr<chunk_core::ChunkExecutor> executor_;
  chunk_core::TripleBuffer<chunk_core::ActionChunk> buffer_;
  std::uint64_t seq_ = 0;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_;
};

}  // namespace chunk_controller
