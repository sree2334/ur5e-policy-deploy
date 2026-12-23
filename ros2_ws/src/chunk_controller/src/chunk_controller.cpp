#include "chunk_controller/chunk_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "chunk_controller/conversion.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace chunk_controller {

using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;

bool to_chunk(const trajectory_msgs::msg::JointTrajectory& msg,
              const std::vector<std::string>& joints, chunk_core::ActionChunk& out,
              std::string& error) {
  if (joints.empty() || joints.size() > chunk_core::kMaxJoints) {
    error = "controller has no joints or too many";
    return false;
  }
  if (msg.points.size() < 2) {
    error = "a chunk needs at least two points";
    return false;
  }
  std::vector<std::size_t> column(joints.size());
  for (std::size_t j = 0; j < joints.size(); ++j) {
    const auto it = std::find(msg.joint_names.begin(), msg.joint_names.end(), joints[j]);
    if (it == msg.joint_names.end()) {
      error = "joint '" + joints[j] + "' missing from chunk";
      return false;
    }
    column[j] = static_cast<std::size_t>(it - msg.joint_names.begin());
  }
  const auto ns = [](const builtin_interfaces::msg::Duration& d) {
    return static_cast<std::int64_t>(d.sec) * 1'000'000'000 + d.nanosec;
  };
  const std::int64_t step_ns =
      ns(msg.points[1].time_from_start) - ns(msg.points[0].time_from_start);
  if (step_ns <= 0) {
    error = "points must be increasing in time_from_start";
    return false;
  }
  const std::size_t steps = std::min(msg.points.size(), chunk_core::kMaxSteps);
  for (std::size_t i = 0; i < steps; ++i) {
    const auto& p = msg.points[i];
    if (p.positions.size() != msg.joint_names.size()) {
      error = "point " + std::to_string(i) + " has the wrong number of positions";
      return false;
    }
    // Allow 1 us of jitter: senders often build time_from_start from floating-point seconds.
    const std::int64_t expected = static_cast<std::int64_t>(i) * step_ns;
    if (std::llabs(ns(p.time_from_start) - ns(msg.points[0].time_from_start) - expected) > 1000) {
      error = "points must be evenly spaced in time";
      return false;
    }
    for (std::size_t j = 0; j < joints.size(); ++j) {
      const double v = p.positions[column[j]];
      if (!std::isfinite(v)) {
        error = "non-finite position in point " + std::to_string(i);
        return false;
      }
      out.actions[i][j] = v;
    }
  }
  out.t0_ns = static_cast<std::int64_t>(msg.header.stamp.sec) * 1'000'000'000 +
              msg.header.stamp.nanosec + ns(msg.points[0].time_from_start);
  out.step_ns = step_ns;
  out.steps = steps;
  out.joints = joints.size();
  return true;
}

CallbackReturn ChunkController::on_init() {
  auto_declare<std::vector<std::string>>("joints", {});
  auto_declare<std::string>("strategy", "cross_fade");
  auto_declare<std::string>("interpolation", "catmull_rom");
  auto_declare<double>("blend_ms", 100.0);
  auto_declare<double>("ensemble_m", 0.01);
  auto_declare<std::vector<double>>("max_velocity", {});
  auto_declare<std::vector<double>>("max_acceleration", {});
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration ChunkController::command_interface_configuration() const {
  InterfaceConfiguration cfg{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto& j : joints_) cfg.names.push_back(j + "/position");
  return cfg;
}

InterfaceConfiguration ChunkController::state_interface_configuration() const {
  InterfaceConfiguration cfg{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto& j : joints_) cfg.names.push_back(j + "/position");
  return cfg;
}

CallbackReturn ChunkController::on_configure(const rclcpp_lifecycle::State&) {
  auto node = get_node();
  joints_ = node->get_parameter("joints").as_string_array();
  if (joints_.empty() || joints_.size() > chunk_core::kMaxJoints) {
    RCLCPP_ERROR(node->get_logger(), "'joints' must list 1 to %zu joints", chunk_core::kMaxJoints);
    return CallbackReturn::ERROR;
  }

  chunk_core::ExecutorConfig cfg;
  const std::string strategy = node->get_parameter("strategy").as_string();
  if (strategy == "switch_on_arrival") {
    cfg.strategy = chunk_core::Strategy::kSwitchOnArrival;
  } else if (strategy == "latency_skip") {
    cfg.strategy = chunk_core::Strategy::kLatencySkip;
  } else if (strategy == "cross_fade") {
    cfg.strategy = chunk_core::Strategy::kCrossFade;
  } else if (strategy == "temporal_ensemble") {
    cfg.strategy = chunk_core::Strategy::kTemporalEnsemble;
  } else {
    RCLCPP_ERROR(node->get_logger(), "unknown strategy '%s'", strategy.c_str());
    return CallbackReturn::ERROR;
  }
  const std::string interp = node->get_parameter("interpolation").as_string();
  if (interp == "zero_order_hold") {
    cfg.interpolation = chunk_core::Interpolation::kZeroOrderHold;
  } else if (interp == "linear") {
    cfg.interpolation = chunk_core::Interpolation::kLinear;
  } else if (interp == "catmull_rom") {
    cfg.interpolation = chunk_core::Interpolation::kCatmullRom;
  } else {
    RCLCPP_ERROR(node->get_logger(), "unknown interpolation '%s'", interp.c_str());
    return CallbackReturn::ERROR;
  }
  cfg.joints = joints_.size();
  cfg.control_period_ns = static_cast<std::int64_t>(1e9 / get_update_rate());
  cfg.blend_ns = static_cast<std::int64_t>(node->get_parameter("blend_ms").as_double() * 1e6);
  cfg.ensemble_m = node->get_parameter("ensemble_m").as_double();
  const auto vmax = node->get_parameter("max_velocity").as_double_array();
  const auto amax = node->get_parameter("max_acceleration").as_double_array();
  for (const auto* limits : {&vmax, &amax}) {
    if (!limits->empty() && limits->size() != joints_.size()) {
      RCLCPP_ERROR(node->get_logger(), "limit arrays must be empty or have one value per joint");
      return CallbackReturn::ERROR;
    }
  }
  for (std::size_t j = 0; j < joints_.size(); ++j) {
    cfg.max_velocity[j] = vmax.empty() ? 0.0 : vmax[j];
    cfg.max_acceleration[j] = amax.empty() ? 0.0 : amax[j];
  }
  executor_ = std::make_unique<chunk_core::ChunkExecutor>(cfg);

  sub_ = node->create_subscription<trajectory_msgs::msg::JointTrajectory>(
      "~/chunk", rclcpp::SystemDefaultsQoS(),
      [this](const trajectory_msgs::msg::JointTrajectory& msg) { on_chunk(msg); });
  RCLCPP_INFO(node->get_logger(), "configured for %zu joints, strategy %s, %u Hz", joints_.size(),
              strategy.c_str(), get_update_rate());
  return CallbackReturn::SUCCESS;
}

void ChunkController::on_chunk(const trajectory_msgs::msg::JointTrajectory& msg) {
  chunk_core::ActionChunk& slot = buffer_.write_slot();
  std::string error;
  if (!to_chunk(msg, joints_, slot, error)) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                         "dropping chunk: %s", error.c_str());
    return;
  }
  slot.seq = ++seq_;
  buffer_.publish();
}

CallbackReturn ChunkController::on_activate(const rclcpp_lifecycle::State&) {
  chunk_core::JointVec q{};
  for (std::size_t j = 0; j < joints_.size(); ++j) {
    const auto value = state_interfaces_[j].get_optional();
    if (!value || !std::isfinite(*value)) {
      RCLCPP_ERROR(get_node()->get_logger(), "no valid position for '%s'", joints_[j].c_str());
      return CallbackReturn::ERROR;
    }
    q[j] = *value;
  }
  executor_->reset(q);  // hold the current position until the first chunk arrives
  buffer_.update();     // drop any chunk received while inactive
  return CallbackReturn::SUCCESS;
}

CallbackReturn ChunkController::on_deactivate(const rclcpp_lifecycle::State&) {
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type ChunkController::update(const rclcpp::Time& time,
                                                          const rclcpp::Duration&) {
  const bool fresh = buffer_.update();
  const chunk_core::JointVec& cmd =
      executor_->update(time.nanoseconds(), fresh ? &buffer_.read() : nullptr);
  for (std::size_t j = 0; j < joints_.size(); ++j) (void)command_interfaces_[j].set_value(cmd[j]);
  return controller_interface::return_type::OK;
}

}  // namespace chunk_controller

PLUGINLIB_EXPORT_CLASS(chunk_controller::ChunkController, controller_interface::ControllerInterface)
