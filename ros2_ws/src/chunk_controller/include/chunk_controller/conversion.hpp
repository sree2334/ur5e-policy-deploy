#pragma once

#include <string>
#include <vector>

#include "chunk_core/types.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace chunk_controller {

// Converts an action chunk sent as a JointTrajectory into chunk_core's fixed-size ActionChunk.
//
// Conventions: header.stamp is the time of the observation the chunk was planned from (not the
// send time), points are evenly spaced in time_from_start, and joint_names may come in any order.
// Runs in the subscription callback, never on the control thread.
bool to_chunk(const trajectory_msgs::msg::JointTrajectory& msg,
              const std::vector<std::string>& joints, chunk_core::ActionChunk& out,
              std::string& error);

}  // namespace chunk_controller
