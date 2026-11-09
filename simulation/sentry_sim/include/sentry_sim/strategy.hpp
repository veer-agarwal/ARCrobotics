#pragma once

// ROS-independent BT nodes. Strategy and sequencing live in the XML; this
// boundary exposes only referee observations and asynchronous action primitives.
#include <behaviortree_cpp_v3/bt_factory.h>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

namespace arc_strategy
{
enum class Progress { Pending, Running, Succeeded, Failed, Canceled };
struct Motion
{
  std::string kind, goal, mode, frame;
  double x = 0, y = 0, yaw = 0, timeout = 120;
  Progress progress = Progress::Pending;
  bool cancel = false;
};
struct Context
{
  double now = 0, sim_time = 0, clock_received = -1;
  double game_received = -1, robot_received = -1;
  int game_sources = 0, robot_sources = 0, mission_sources = 0;
  int game_progress = 0, remaining = 0, hp = 0, heat = 0;
  bool blue = false, action_fault = false;
  std::string mission = "WAITING_FOR_STATE", mode = "stopped", goal, detail;
  std::function<void(std::shared_ptr<Motion>)> submit;
  std::function<void()> stop;
  std::function<void(double, double)> aim;
};

inline BT::NodeStatus result(bool value)
{
  return value ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}
template<typename T> T input(BT::TreeNode& node, const char* key)
{
  auto value = node.getInput<T>(key);
  if (!value) throw BT::RuntimeError(node.name(), ": ", value.error());
  return value.value();
}
inline double finite_input(BT::TreeNode& node, const char* key, bool positive = false)
{
  const double value = input<double>(node, key);
  if (!std::isfinite(value) || (positive && value <= 0))
    throw BT::RuntimeError(node.name(), ": invalid ", key);
  return value;
}

class MotionNode : public BT::StatefulActionNode
{
public:
  MotionNode(const std::string& name, const BT::NodeConfiguration& config,
             Context& context, std::string kind)
  : BT::StatefulActionNode(name, config), context_(context), kind_(std::move(kind)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("goal"), BT::InputPort<std::string>("frame", "map", "pose frame"),
      BT::InputPort<std::string>("mode", "patrol", "telemetry mode"), BT::InputPort<double>("x", 0.0, "metres"),
      BT::InputPort<double>("y", 0.0, "metres"), BT::InputPort<double>("yaw", 0.0, "radians"),
      BT::InputPort<double>("timeout_s", 120.0, "simulated seconds"), BT::InputPort<bool>("once", false, "skip after success")};
  }
  BT::NodeStatus onStart() override
  {
    if (input<bool>(*this, "once") && completed_) return BT::NodeStatus::SUCCESS;
    operation_ = std::make_shared<Motion>();
    operation_->kind = kind_;
    operation_->goal = input<std::string>(*this, "goal");
    operation_->frame = input<std::string>(*this, "frame");
    operation_->mode = input<std::string>(*this, "mode");
    operation_->x = finite_input(*this, "x");
    operation_->y = finite_input(*this, "y");
    operation_->yaw = finite_input(*this, "yaw");
    operation_->timeout = finite_input(*this, "timeout_s", true);
    context_.mode = operation_->mode;
    context_.goal = operation_->goal;
    context_.detail = "waiting for Nav2 action acceptance";
    context_.submit(operation_);
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override
  {
    if (operation_->progress == Progress::Succeeded) {
      completed_ = true;
      return BT::NodeStatus::SUCCESS;
    }
    if (operation_->progress == Progress::Failed || operation_->progress == Progress::Canceled) {
      context_.action_fault = true;
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override
  {
    if (operation_) operation_->cancel = true;
  }
private:
  Context& context_;
  std::string kind_;
  std::shared_ptr<Motion> operation_;
  bool completed_ = false;
};

class HoldNode : public BT::StatefulActionNode
{
public:
  HoldNode(const std::string& name, const BT::NodeConfiguration& config, Context& context)
  : BT::StatefulActionNode(name, config), context_(context) {}
  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus onStart() override
  {
    context_.mode = "holding";
    context_.detail = "destination reached";
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override { return BT::NodeStatus::RUNNING; }
  void onHalted() override {}
private:
  Context& context_;
};

class SweepNode : public BT::StatefulActionNode
{
public:
  SweepNode(const std::string& name, const BT::NodeConfiguration& config, Context& context)
  : BT::StatefulActionNode(name, config), context_(context) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("period_s", 6.0, "simulated seconds"), BT::InputPort<double>("yaw_deg", 45.0, "degrees"),
            BT::InputPort<double>("pitch_deg", 0.0, "degrees")};
  }
  BT::NodeStatus onStart() override { return onRunning(); }
  BT::NodeStatus onRunning() override
  {
    constexpr double pi = 3.14159265358979323846;
    const double period = finite_input(*this, "period_s", true);
    const double yaw = finite_input(*this, "yaw_deg") * pi / 180.0;
    const double pitch = finite_input(*this, "pitch_deg") * pi / 180.0;
    if (context_.aim) context_.aim(yaw * std::sin(context_.sim_time * 2 * pi / period), pitch);
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {}
private:
  Context& context_;
};

inline void register_nodes(BT::BehaviorTreeFactory& factory, Context& context)
{
  using BT::NodeStatus;
  factory.registerSimpleCondition("InputsValid", [&context](BT::TreeNode& node) {
    std::string fault;
    if (context.game_sources > 1 || context.robot_sources > 1 || context.mission_sources > 1)
      fault = "FAULT_DUPLICATE_SOURCE";
    else if (context.game_received < 0 || context.robot_received < 0)
      fault = "WAITING_FOR_STATE";
    else if (context.game_sources != 1 || context.robot_sources != 1 ||
      context.now - context.game_received > finite_input(node, "timeout_s", true) ||
      context.now - context.robot_received > finite_input(node, "timeout_s", true) ||
      context.clock_received < 0 ||
      context.now - context.clock_received > finite_input(node, "clock_timeout_s", true))
      fault = "FAULT_STALE_STATE";
    node.setOutput("fault", fault);
    return result(fault.empty());
  }, {BT::InputPort<double>("timeout_s", 1.5, "wall seconds"),
      BT::InputPort<double>("clock_timeout_s", 0.5, "wall seconds"), BT::OutputPort<std::string>("fault")});
  factory.registerSimpleCondition("MatchRunning", [&context](BT::TreeNode& node) {
    return result(context.game_progress == input<int>(node, "progress") &&
      context.remaining >= input<int>(node, "minimum_remaining_s") &&
      context.remaining <= input<int>(node, "maximum_remaining_s"));
  }, {BT::InputPort<int>("progress", 4, "running phase"), BT::InputPort<int>("minimum_remaining_s", 0, "seconds"),
      BT::InputPort<int>("maximum_remaining_s", 300, "seconds")});
  factory.registerSimpleCondition("RobotHealthy", [&context](BT::TreeNode& node) {
    return result(context.hp >= input<int>(node, "minimum_hp") &&
                  context.heat <= input<int>(node, "maximum_heat"));
  }, {BT::InputPort<int>("minimum_hp"), BT::InputPort<int>("maximum_heat")});
  factory.registerSimpleCondition("TeamIs", [&context](BT::TreeNode& node) {
    const auto team = input<std::string>(node, "team");
    if (team != "red" && team != "blue") throw BT::RuntimeError("TeamIs needs red or blue");
    return result(context.blue == (team == "blue"));
  }, {BT::InputPort<std::string>("team")});
  factory.registerSimpleCondition("ActionHealthy", [&context](BT::TreeNode&) {
    return result(!context.action_fault);
  });
  factory.registerSimpleAction("Mission", [&context](BT::TreeNode& node) {
    context.mission = input<std::string>(node, "state");
    return NodeStatus::SUCCESS;
  }, {BT::InputPort<std::string>("state")});
  factory.registerSimpleAction("Stop", [&context](BT::TreeNode& node) {
    context.stop();
    context.mission = input<std::string>(node, "mission");
    context.mode = "stopped";
    context.goal.clear();
    context.detail = "tree stopped motion: " + context.mission;
    if (context.mission == "STANDBY") context.action_fault = false;
    return NodeStatus::SUCCESS;
  }, {BT::InputPort<std::string>("mission")});
  for (const std::string kind : {"Navigate", "Spin"}) {
    factory.registerBuilder<MotionNode>(kind, [&context, kind](const std::string& name,
      const BT::NodeConfiguration& config) {
      return std::make_unique<MotionNode>(name, config, context, kind);
    });
  }
  factory.registerBuilder<HoldNode>("Hold", [&context](const std::string& name,
    const BT::NodeConfiguration& config) { return std::make_unique<HoldNode>(name, config, context); });
  factory.registerBuilder<SweepNode>("Sweep", [&context](const std::string& name,
    const BT::NodeConfiguration& config) { return std::make_unique<SweepNode>(name, config, context); });
}
}  // namespace arc_strategy
