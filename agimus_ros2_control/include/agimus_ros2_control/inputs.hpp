#pragma once

#include <agimus_msgs/msg/mpc_input.hpp>
#include <chrono>
#include <cstddef>
#include <geometry_msgs/msg/pose.hpp>
#include <memory>
#include <optional>
#include <pinocchio/multibody/fwd.hpp>
#include <pinocchio/spatial/se3.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <string>
#include <utility>
#include <vector>

#include "agimus_ros2_control/input_slots.hpp"

namespace tf2_ros {
class Buffer;
class TransformListener;
}  // namespace tf2_ros

// The controller's subscriptions, apart from it: each subscribed type
// instantiates rclcpp templates, which in agimus_controller_configure.cpp
// would put it above 2 GB of compile memory. Setup only.

namespace agimus_ros2_control {

/// Poses from non-real-time callbacks to the solver thread: one slot per
/// Ocp::input_transforms() entry (empty: none) and one per moving geometry
/// (empty: nothing received yet).
struct PoseSlots {
  using Slot = realtime_tools::RealtimeBuffer<std::optional<pinocchio::SE3>>;
  PoseSlots(std::size_t n_transforms, std::vector<pinocchio::GeomIndex> indexes)
      : transforms(n_transforms),
        geometries(indexes.size()),
        geometry_indexes(std::move(indexes)) {}
  std::vector<Slot> transforms;
  std::vector<Slot> geometries;
  std::vector<pinocchio::GeomIndex> geometry_indexes;  // of geometries
};

/// Reads one message of each transient-local std_msgs/String topic into its
/// string, on a node and executor of its own (never the controller manager's),
/// for at most `timeout`. Returns the topics that sent nothing.
std::vector<std::string> read_descriptions(
    const rclcpp::Node::SharedPtr& node,
    const std::vector<std::pair<std::string, std::string*>>& topics,
    std::chrono::duration<double> timeout);

/// mpc_input into `slots`, as the Python node: best effort, depth 1000. The
/// callback owns the slots: one still running after a cleanup writes into
/// slots no one reads any more (as the other callbacks here).
rclcpp::Subscription<agimus_msgs::msg::MpcInput>::SharedPtr subscribe_mpc_input(
    rclcpp_lifecycle::LifecycleNode& node, std::shared_ptr<InputSlots> slots);

/// One geometry_msgs/Pose topic per moving geometry, into slots->geometries.
std::vector<rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr>
subscribe_geometries(rclcpp_lifecycle::LifecycleNode& node,
                     const std::vector<std::string>& topics,
                     std::shared_ptr<PoseSlots> slots);

/// The tf2 lookups of subscribe_transforms. Destroyed timer first.
struct TransformInputs {
  ~TransformInputs();
  std::shared_ptr<tf2_ros::Buffer> buffer;
  std::unique_ptr<tf2_ros::TransformListener> listener;
  rclcpp::TimerBase::SharedPtr timer;
};

/// Python update_transforms: every `period`, the latest transform of each
/// (parent, child) pair into slots->transforms, none if it is older than
/// 0.5 s (stamp 0: a static transform, never old) or missing.
std::unique_ptr<TransformInputs> subscribe_transforms(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
    std::vector<std::pair<std::string, std::string>> pairs,
    std::chrono::nanoseconds period, std::shared_ptr<PoseSlots> slots);

}  // namespace agimus_ros2_control
