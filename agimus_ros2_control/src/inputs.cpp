#include "agimus_ros2_control/inputs.hpp"

#include <algorithm>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <type_traits>

#include "agimus_ros2_control/conversions.hpp"

namespace agimus_ros2_control {

/// Python ros_pose_to_se3 and transform_msg_to_se3: the quaternion is
/// normalized.
pinocchio::SE3 to_se3(double x, double y, double z, double qx, double qy,
                      double qz, double qw) {
  Eigen::Quaterniond q(qw, qx, qy, qz);
  q.normalize();
  return {q.toRotationMatrix(), Eigen::Vector3d(x, y, z)};
}

/// One pair of subscribe_transforms. Not real time: allocates and logs.
std::optional<pinocchio::SE3> look_up_transform(const tf2_ros::Buffer& buffer,
                                                const std::string& parent,
                                                const std::string& child,
                                                const rclcpp::Logger& logger,
                                                rclcpp::Clock& clock) {
  const rclcpp::Time now = clock.now();
  try {
    // The latest time, not now: now would interpolate into the future.
    const auto t = buffer.lookupTransform(parent, child, tf2::TimePointZero);
    const rclcpp::Time stamp(t.header.stamp, now.get_clock_type());
    if (stamp.nanoseconds() != 0 && (now - stamp).nanoseconds() > 500000000) {
      RCLCPP_INFO_THROTTLE(
          logger, clock, 1000,
          "Transform %s to %s is too old. Latest time is %d.%09u",
          parent.c_str(), child.c_str(), t.header.stamp.sec,
          t.header.stamp.nanosec);
      return std::nullopt;
    }
    const auto& tr = t.transform.translation;
    const auto& r = t.transform.rotation;
    return to_se3(tr.x, tr.y, tr.z, r.x, r.y, r.z, r.w);
  } catch (const tf2::TransformException& e) {
    RCLCPP_INFO_THROTTLE(logger, clock, 1000,
                         "Could not transform %s to %s: %s", parent.c_str(),
                         child.c_str(), e.what());
    return std::nullopt;
  }
}

std::vector<std::string> read_descriptions(
    const rclcpp::Node::SharedPtr& node,
    const std::vector<std::pair<std::string, std::string*>>& topics,
    std::chrono::duration<double> timeout) {
  const auto qos = rclcpp::QoS(1).transient_local().reliable();
  std::vector<char> received(topics.size(), 0);
  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> subs;
  for (std::size_t i = 0; i < topics.size(); ++i) {
    subs.push_back(node->create_subscription<std_msgs::msg::String>(
        topics[i].first, qos,
        [&topics, &received, i](const std_msgs::msg::String& msg) {
          *topics[i].second = msg.data;
          received[i] = 1;
        }));
  }
  rclcpp::ExecutorOptions options;
  options.context = node->get_node_base_interface()->get_context();
  rclcpp::executors::SingleThreadedExecutor executor(options);
  executor.add_node(node);
  const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
  while (std::count(received.begin(), received.end(), 0) > 0 &&
         std::chrono::steady_clock::now() < deadline &&
         rclcpp::ok(options.context)) {
    // spin_once waits for work (up to 10 ms): no busy loop.
    executor.spin_once(std::chrono::milliseconds(10));
  }
  std::vector<std::string> missing;
  for (std::size_t i = 0; i < topics.size(); ++i) {
    if (!received[i]) missing.push_back(topics[i].first);
  }
  return missing;
}

rclcpp::Subscription<agimus_msgs::msg::MpcInput>::SharedPtr subscribe_mpc_input(
    rclcpp_lifecycle::LifecycleNode& node, std::shared_ptr<InputSlots> slots) {
  return node.create_subscription<agimus_msgs::msg::MpcInput>(
      "mpc_input", rclcpp::QoS(1000).best_effort(),
      [slots = std::move(slots),
       clock = node.get_clock()](const agimus_msgs::msg::MpcInput& msg) {
        agimus_controller::WeightedTrajectoryPoint* slot = slots->acquire();
        if (slot == nullptr) return;
        const std::chrono::nanoseconds now(clock->now().nanoseconds());
        if (mpc_input_to_point(msg, now, *slot) ==
            agimus_controller::Status::kOk) {
          slots->publish(slot);
        } else {
          slots->drop(slot);  // wrong sizes: counted
        }
      });
}

std::vector<rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr>
subscribe_geometries(rclcpp_lifecycle::LifecycleNode& node,
                     const std::vector<std::string>& topics,
                     std::shared_ptr<PoseSlots> slots) {
  std::vector<rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr> subs;
  for (std::size_t i = 0; i < topics.size(); ++i) {
    subs.push_back(node.create_subscription<geometry_msgs::msg::Pose>(
        topics[i], rclcpp::QoS(10),
        [slots, i](const geometry_msgs::msg::Pose& msg) {
          const auto& p = msg.position;
          const auto& q = msg.orientation;
          slots->geometries[i].writeFromNonRT(
              to_se3(p.x, p.y, p.z, q.x, q.y, q.z, q.w));
        }));
  }
  return subs;
}

TransformInputs::~TransformInputs() = default;

namespace {

template <class T, class = void>
struct TakesNodeInterfaces : std::false_type {};
template <class T>
struct TakesNodeInterfaces<T, std::void_t<typename T::RequiredInterfaces>>
    : std::true_type {};

// tf2_ros of rolling takes the node's interfaces, before it the node pointer.
template <class Listener = tf2_ros::TransformListener>
std::unique_ptr<Listener> make_listener(
    tf2::BufferCore& buffer,
    const rclcpp_lifecycle::LifecycleNode::SharedPtr& node) {
  if constexpr (TakesNodeInterfaces<Listener>::value) {
    return std::make_unique<Listener>(buffer, *node, false);
  } else {
    return std::make_unique<Listener>(buffer, node, false);
  }
}

}  // namespace

std::unique_ptr<TransformInputs> subscribe_transforms(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
    std::vector<std::pair<std::string, std::string>> pairs,
    std::chrono::nanoseconds period, std::shared_ptr<PoseSlots> slots) {
  auto inputs = std::make_unique<TransformInputs>();
  inputs->buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  inputs->listener = make_listener(*inputs->buffer, node);
  inputs->timer = node->create_wall_timer(
      period, [slots = std::move(slots), buffer = inputs->buffer,
               pairs = std::move(pairs), logger = node->get_logger(),
               clock = node->get_clock()] {
        for (std::size_t i = 0; i < pairs.size(); ++i) {
          slots->transforms[i].writeFromNonRT(look_up_transform(
              *buffer, pairs[i].first, pairs[i].second, logger, *clock));
        }
      });
  return inputs;
}

}  // namespace agimus_ros2_control
