#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <future>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/move.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>

using namespace std::chrono_literals;

namespace fr3_pick_and_place {

using MoveAction = franka_msgs::action::Move;
using GraspAction = franka_msgs::action::Grasp;
using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
using MoveActionClient = rclcpp_action::Client<MoveAction>;
using GraspActionClient = rclcpp_action::Client<GraspAction>;

struct Waypoint {
  std::string name;
  std::vector<double> positions;
};

struct Configuration {
  bool enabled;
  std::string planning_group;
  std::vector<std::string> joint_names;
  Waypoint home;
  std::array<Waypoint, 4> waypoints;
  double planning_time;
  double velocity_scaling;
  double acceleration_scaling;
  double open_width;
  double grasp_width;
  double gripper_speed;
  double grasp_force;
  double epsilon_inner;
  double epsilon_outer;
};

bool is_finite_positive(double value) {
  return std::isfinite(value) && value > 0.0;
}

template <typename T>
T parameter_or_default(const rclcpp::Node::SharedPtr& node, const std::string& name,
                       T default_value) {
  if (!node->has_parameter(name)) {
    node->declare_parameter<T>(name, std::move(default_value));
  }
  return node->get_parameter(name).get_value<T>();
}

Configuration load_configuration(const rclcpp::Node::SharedPtr& node) {
  Configuration config;
  config.enabled = parameter_or_default(node, "enabled", false);
  config.planning_group = parameter_or_default(node, "planning_group", std::string("fr3_arm"));
  config.joint_names = parameter_or_default(
      node, "joint_names",
      std::vector<std::string>{"fr3_joint1", "fr3_joint2", "fr3_joint3", "fr3_joint4",
                               "fr3_joint5", "fr3_joint6", "fr3_joint7"});
  config.home = {
      "home",
      parameter_or_default(node, "home",
                           std::vector<double>{0.0, -0.785398163, 0.0, -2.356194490, 0.0,
                                               1.570796327, 0.785398163})};

  const std::array<std::string, 4> waypoint_names{
      "approach_pick", "pick", "approach_place", "place"};
  for (std::size_t i = 0; i < waypoint_names.size(); ++i) {
    config.waypoints[i] = {
        waypoint_names[i],
        parameter_or_default(node, "waypoints." + waypoint_names[i], std::vector<double>{})};
  }

  config.planning_time = parameter_or_default(node, "planning_time", 5.0);
  config.velocity_scaling = parameter_or_default(node, "velocity_scaling", 0.1);
  config.acceleration_scaling = parameter_or_default(node, "acceleration_scaling", 0.1);
  config.open_width = parameter_or_default(node, "gripper.open_width", 0.08);
  config.grasp_width = parameter_or_default(node, "gripper.grasp_width", 0.0);
  config.gripper_speed = parameter_or_default(node, "gripper.speed", 0.05);
  config.grasp_force = parameter_or_default(node, "gripper.force", 0.0);
  config.epsilon_inner = parameter_or_default(node, "gripper.epsilon_inner", 0.005);
  config.epsilon_outer = parameter_or_default(node, "gripper.epsilon_outer", 0.005);
  return config;
}

bool validate_configuration(const Configuration& config, const rclcpp::Logger& logger) {
  if (config.planning_group.empty()) {
    RCLCPP_ERROR(logger, "The planning_group parameter must not be empty.");
    return false;
  }
  if (config.joint_names.size() != 7) {
    RCLCPP_ERROR(logger, "joint_names must contain the seven FR3 arm joints.");
    return false;
  }
  const std::set<std::string> unique_joint_names(config.joint_names.begin(),
                                                 config.joint_names.end());
  if (unique_joint_names.size() != config.joint_names.size() ||
      std::any_of(config.joint_names.begin(), config.joint_names.end(),
                  [](const auto& name) { return name.empty(); })) {
    RCLCPP_ERROR(logger, "joint_names must contain seven unique, non-empty names.");
    return false;
  }

  const auto validate_waypoint = [&config, &logger](const Waypoint& waypoint) {
    if (waypoint.positions.size() != config.joint_names.size()) {
      RCLCPP_ERROR(logger, "Waypoint '%s' must have seven joint positions in radians.",
                   waypoint.name.c_str());
      return false;
    }
    if (std::any_of(waypoint.positions.begin(), waypoint.positions.end(),
                    [](double value) { return !std::isfinite(value); })) {
      RCLCPP_ERROR(logger, "Waypoint '%s' contains a non-finite joint position.",
                   waypoint.name.c_str());
      return false;
    }
    return true;
  };
  if (!validate_waypoint(config.home)) {
    return false;
  }
  for (const auto& waypoint : config.waypoints) {
    if (!validate_waypoint(waypoint)) {
      return false;
    }
  }

  if (!is_finite_positive(config.planning_time) ||
      !std::isfinite(config.velocity_scaling) || config.velocity_scaling <= 0.0 ||
      config.velocity_scaling > 1.0 || !std::isfinite(config.acceleration_scaling) ||
      config.acceleration_scaling <= 0.0 || config.acceleration_scaling > 1.0) {
    RCLCPP_ERROR(logger, "Planning time must be positive and scaling factors must be in (0, 1].");
    return false;
  }
  if (!std::isfinite(config.open_width) || config.open_width <= 0.0 ||
      config.open_width > 0.08 || !std::isfinite(config.grasp_width) ||
      config.grasp_width <= 0.0 || config.grasp_width >= config.open_width ||
      !is_finite_positive(config.gripper_speed) || config.gripper_speed > 0.1 ||
      !is_finite_positive(config.grasp_force) || config.grasp_force > 70.0 ||
      !std::isfinite(config.epsilon_inner) || config.epsilon_inner < 0.0 ||
      !std::isfinite(config.epsilon_outer) || config.epsilon_outer < 0.0) {
    RCLCPP_ERROR(logger, "Gripper settings are incomplete or outside their supported ranges.");
    return false;
  }
  return true;
}

class PickAndPlaceSequence {
 public:
  PickAndPlaceSequence(const rclcpp::Node::SharedPtr& node, MoveGroupInterface& move_group,
                       const Configuration& config)
      : node_(node),
        move_group_(move_group),
        config_(config),
        move_client_(rclcpp_action::create_client<MoveAction>(node_, "/franka_gripper/move")),
        grasp_client_(rclcpp_action::create_client<GraspAction>(node_, "/franka_gripper/grasp")) {}

  bool execute() {
    if (!move_client_->wait_for_action_server(5s)) {
      RCLCPP_ERROR(node_->get_logger(), "Gripper move action '/franka_gripper/move' is unavailable.");
      return false;
    }
    if (!grasp_client_->wait_for_action_server(5s)) {
      RCLCPP_ERROR(node_->get_logger(),
                   "Gripper grasp action '/franka_gripper/grasp' is unavailable.");
      return false;
    }

    move_group_.setPlanningTime(config_.planning_time);
    move_group_.setMaxVelocityScalingFactor(config_.velocity_scaling);
    move_group_.setMaxAccelerationScalingFactor(config_.acceleration_scaling);

    if (!move_to(config_.home)) {
      return false;
    }

    if (!move_to(config_.waypoints[0])) {
      return false;
    }
    RCLCPP_INFO(node_->get_logger(), "Opening gripper at the approach-pick waypoint.");
    if (!open_gripper()) {
      return false;
    }

    if (!move_to(config_.waypoints[1])) {
      return false;
    }

    RCLCPP_INFO(node_->get_logger(), "Closing gripper at the pick waypoint.");
    if (!close_gripper()) {
      return false;
    }

    RCLCPP_INFO(node_->get_logger(),
                "Retracting to the approach-pick waypoint with the object attached.");
    if (!move_to(config_.waypoints[0])) {
      return false;
    }
    if (!move_to(config_.waypoints[2])) {
      return false;
    }
    if (!move_to(config_.waypoints[3])) {
      return false;
    }

    RCLCPP_INFO(node_->get_logger(), "Opening gripper at the place waypoint.");
    if (!open_gripper()) {
      return false;
    }
    if (!move_to(config_.waypoints[2])) {
      return false;
    }
    if (!move_to(config_.home)) {
      return false;
    }
    RCLCPP_INFO(node_->get_logger(), "Closing gripper at home without grasping an object.");
    if (!move_gripper_to_width(config_.grasp_width)) {
      return false;
    }
    RCLCPP_INFO(node_->get_logger(), "Pick-and-place sequence completed.");
    return true;
  }

 private:
  bool move_to(const Waypoint& waypoint) {
    std::map<std::string, double> joint_targets;
    for (std::size_t i = 0; i < config_.joint_names.size(); ++i) {
      joint_targets.emplace(config_.joint_names[i], waypoint.positions[i]);
    }
    if (!move_group_.setJointValueTarget(joint_targets)) {
      RCLCPP_ERROR(node_->get_logger(), "MoveIt rejected joint targets for waypoint '%s'.",
                   waypoint.name.c_str());
      return false;
    }

    RCLCPP_INFO(node_->get_logger(), "Planning and moving to waypoint '%s'.",
                waypoint.name.c_str());
    const auto result = move_group_.move();
    if (!static_cast<bool>(result)) {
      RCLCPP_ERROR(node_->get_logger(), "MoveIt failed to reach waypoint '%s' (error %d).",
                   waypoint.name.c_str(), result.val);
      return false;
    }
    return true;
  }

  bool open_gripper() {
    return move_gripper_to_width(config_.open_width);
  }

  bool move_gripper_to_width(double width) {
    MoveAction::Goal goal;
    goal.width = width;
    goal.speed = config_.gripper_speed;

    auto goal_future = move_client_->async_send_goal(goal);
    if (goal_future.wait_for(10s) != std::future_status::ready) {
      RCLCPP_ERROR(node_->get_logger(), "Timed out waiting for gripper move goal response.");
      return false;
    }
    const auto goal_handle = goal_future.get();
    if (!goal_handle) {
      RCLCPP_ERROR(node_->get_logger(), "Gripper rejected the move command.");
      return false;
    }

    auto result_future = move_client_->async_get_result(goal_handle);
    if (result_future.wait_for(30s) != std::future_status::ready) {
      move_client_->async_cancel_goal(goal_handle);
      RCLCPP_ERROR(node_->get_logger(), "Timed out moving the gripper; cancellation requested.");
      return false;
    }
    const auto result = result_future.get();
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED || !result.result ||
        !result.result->success) {
      RCLCPP_ERROR(node_->get_logger(), "Gripper move failed: %s",
                   result.result ? result.result->error.c_str() : "no action result");
      return false;
    }
    return true;
  }

  bool close_gripper() {
    GraspAction::Goal goal;
    goal.width = config_.grasp_width;
    goal.speed = config_.gripper_speed;
    goal.force = config_.grasp_force;
    goal.epsilon.inner = config_.epsilon_inner;
    goal.epsilon.outer = config_.epsilon_outer;

    auto goal_future = grasp_client_->async_send_goal(goal);
    if (goal_future.wait_for(10s) != std::future_status::ready) {
      RCLCPP_ERROR(node_->get_logger(), "Timed out waiting for gripper grasp goal response.");
      return false;
    }
    const auto goal_handle = goal_future.get();
    if (!goal_handle) {
      RCLCPP_ERROR(node_->get_logger(), "Gripper rejected the grasp command.");
      return false;
    }

    auto result_future = grasp_client_->async_get_result(goal_handle);
    if (result_future.wait_for(30s) != std::future_status::ready) {
      grasp_client_->async_cancel_goal(goal_handle);
      RCLCPP_ERROR(node_->get_logger(), "Timed out grasping; cancellation requested.");
      return false;
    }
    const auto result = result_future.get();
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED || !result.result ||
        !result.result->success) {
      RCLCPP_ERROR(node_->get_logger(), "Gripper failed to grasp: %s",
                   result.result ? result.result->error.c_str() : "no action result");
      return false;
    }
    return true;
  }

  rclcpp::Node::SharedPtr node_;
  MoveGroupInterface& move_group_;
  const Configuration& config_;
  MoveActionClient::SharedPtr move_client_;
  GraspActionClient::SharedPtr grasp_client_;
};

}  // namespace fr3_pick_and_place

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("pick_and_place", node_options);
  const auto logger = node->get_logger();

  const auto config = fr3_pick_and_place::load_configuration(node);
  if (!fr3_pick_and_place::validate_configuration(config, logger)) {
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });

  int exit_code = 0;
  try {
    fr3_pick_and_place::MoveGroupInterface move_group(node, config.planning_group);
    fr3_pick_and_place::PickAndPlaceSequence sequence(node, move_group, config);
    std::atomic_bool sequence_running{false};
    auto sequence_callback_group =
        node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    auto start_service = node->create_service<std_srvs::srv::Trigger>(
        "/pick_and_place/start_cycle",
        [&config, &sequence, &sequence_running](
            const std::shared_ptr<std_srvs::srv::Trigger::Request>,
            std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          if (!config.enabled) {
            response->success = false;
            response->message = "Cycle execution is disabled by the enabled parameter.";
            return;
          }

          bool expected = false;
          if (!sequence_running.compare_exchange_strong(expected, true)) {
            response->success = false;
            response->message = "A pick-and-place cycle is already running.";
            return;
          }

          RCLCPP_INFO(rclcpp::get_logger("pick_and_place"),
                      "Starting a requested pick-and-place cycle.");
          try {
            response->success = sequence.execute();
            response->message = response->success
                                    ? "Pick-and-place cycle completed."
                                    : "Pick-and-place cycle failed; inspect node logs.";
          } catch (const std::exception& exception) {
            response->success = false;
            response->message = std::string("Pick-and-place cycle failed: ") + exception.what();
            RCLCPP_ERROR(rclcpp::get_logger("pick_and_place"), "%s",
                         response->message.c_str());
          }
          sequence_running.store(false);
        },
        rclcpp::ServicesQoS(), sequence_callback_group);

    if (!config.enabled) {
      RCLCPP_WARN(logger, "Cycle service is idle: set 'enabled' to true only after validation.");
    }
    RCLCPP_INFO(logger, "Waiting for cycle requests on /pick_and_place/start_cycle.");
    spin_thread.join();
  } catch (const std::exception& exception) {
    RCLCPP_ERROR(logger, "Pick-and-place failed: %s", exception.what());
    exit_code = 1;
  }

  executor.cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  rclcpp::shutdown();
  return exit_code;
}
