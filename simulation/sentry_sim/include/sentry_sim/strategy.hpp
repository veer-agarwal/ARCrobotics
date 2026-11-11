#pragma once

// ROS-independent BT nodes. Strategy and sequencing live in the XML; this
// boundary exposes only referee observations and asynchronous action primitives.
#include <behaviortree_cpp_v3/bt_factory.h>
#include <behaviortree_cpp_v3/xml_parsing.h>
#include <cmath>
#include <functional>
#include <memory>
#include <set>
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
  // /arc/referee/ammo is the dashboard's manual simulation value. It is
  // retained and sent only on change, so it has no freshness check; it is
  // unknown until one sample arrives from exactly one publisher.
  int ammo = 0, ammo_sources = 0;
  double ammo_received = -1;
  bool blue = false, action_fault = false;
  std::string mission = "WAITING_FOR_STATE", mode = "stopped", goal, detail;
  // The rules tree is separate from the match tree. EvaluateRules ticks it
  // and it records the chosen action and the rule that chose it.
  BT::Tree* rules = nullptr;
  std::string rule, action;
  std::function<void(std::shared_ptr<Motion>)> submit;
  std::function<void()> stop;
  std::function<void(double, double)> aim;
  bool ammo_known() const { return ammo_received >= 0 && ammo_sources == 1; }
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
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("detail", "destination reached", "telemetry detail")};
  }
  BT::NodeStatus onStart() override
  {
    context_.mode = "holding";
    context_.detail = input<std::string>(*this, "detail");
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

// Rule nodes read their ports once, when the rules load. A bad box is then
// rejected before it runs, and a running match never meets a conversion error.
inline std::string literal_port(const BT::TreeNode& node, const char* key)
{
  const auto& ports = node.config().input_ports;
  const auto found = ports.find(key);
  if (found == ports.end() || found->second.empty())
    throw BT::RuntimeError(node.name(), ": missing ", key);
  if (BT::TreeNode::isBlackboardPointer(found->second))
    throw BT::RuntimeError(node.name(), ": ", key, " must be a literal value");
  return found->second;
}

// The Sentry's health scale: real competition HP, 0 to kSentryMaxHp (ARCC Season 2:
// 400 in the Sentry Tournament and 3v3). RobotStatus.current_hp is used as received,
// never rescaled. The Python copy is SENTRY_MAX_HP in sentry_sim/health.py, and
// tests/unit/test_hp_scale.py checks that the two agree.
constexpr int kSentryMaxHp = 400;

// The header line ArcSim wrote into rules files while HP was 0-100. Such a file's hp
// values were meant on that scale; they now read as real HP, so loading one warns.
inline bool says_old_hp_scale(const std::string& text)
{
  return text.find("stat hp (0-100)") != std::string::npos;
}

// One box condition: "<subject> <stat> <op> <value>". Only stats with a live
// simulation source are accepted. The stage time left is not: the fake
// referee publishes a constant, so a rule on it would never change.
class CompareStatNode : public BT::ConditionNode
{
public:
  enum class Stat { Hp, Heat, Ammo };
  enum class Op { Lt, Le, Eq, Ge, Gt };
  CompareStatNode(const std::string& name, const BT::NodeConfiguration& config, const Context& context)
  : BT::ConditionNode(name, config), context_(context)
  {
    const auto subject = literal_port(*this, "subject");
    if (subject != "self")
      throw BT::RuntimeError(name, ": subject ", subject, " has no simulation source; use self");
    const auto stat = literal_port(*this, "stat");
    int maximum = 65535;
    if (stat == "hp") { stat_ = Stat::Hp; maximum = kSentryMaxHp; }  // real HP
    else if (stat == "heat") stat_ = Stat::Heat;
    else if (stat == "ammo") stat_ = Stat::Ammo;
    else if (stat == "points" || stat == "attacked" || stat == "time_left")
      throw BT::RuntimeError(name, ": stat ", stat, " is not wired in the simulation");
    else throw BT::RuntimeError(name, ": unknown stat ", stat);
    const auto op = literal_port(*this, "op");
    if (op == "lt") op_ = Op::Lt;
    else if (op == "le") op_ = Op::Le;
    else if (op == "eq") op_ = Op::Eq;
    else if (op == "ge") op_ = Op::Ge;
    else if (op == "gt") op_ = Op::Gt;
    else throw BT::RuntimeError(name, ": op must be lt, le, eq, ge or gt");
    // BT.CPP's own int conversion is std::stoi, which accepts "63.5" as 63.
    const auto text = literal_port(*this, "value");
    if (text.size() > 5 || text.find_first_not_of("0123456789") != std::string::npos)
      throw BT::RuntimeError(name, ": value must be a whole number");
    value_ = std::stoi(text);
    if (value_ > maximum)
      throw BT::RuntimeError(name, ": ", stat, " value must be from 0 to ", std::to_string(maximum));
  }
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("subject", "self", "self"),
            BT::InputPort<std::string>("stat", "hp, heat or ammo"),
            BT::InputPort<std::string>("op", "lt, le, eq, ge or gt"),
            BT::InputPort<int>("value", "whole number; HP is 0-" + std::to_string(kSentryMaxHp))};
  }
  BT::NodeStatus tick() override
  {
    int actual = context_.hp;
    if (stat_ == Stat::Heat) actual = context_.heat;
    if (stat_ == Stat::Ammo) {
      if (!context_.ammo_known()) return BT::NodeStatus::FAILURE;  // unknown never matches
      actual = context_.ammo;
    }
    switch (op_) {
      case Op::Lt: return result(actual < value_);
      case Op::Le: return result(actual <= value_);
      case Op::Eq: return result(actual == value_);
      case Op::Ge: return result(actual >= value_);
      case Op::Gt: return result(actual > value_);
    }
    return BT::NodeStatus::FAILURE;
  }
private:
  const Context& context_;
  Stat stat_ = Stat::Hp;
  Op op_ = Op::Lt;
  int value_ = 0;
};

// The leaf of a box: records the chosen action and the box (its name) that chose it.
class DecideNode : public BT::SyncActionNode
{
public:
  DecideNode(const std::string& name, const BT::NodeConfiguration& config, Context& context)
  : BT::SyncActionNode(name, config), context_(context), action_(literal_port(*this, "action")) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("action", "an action that the match tree dispatches")};
  }
  const std::string& action() const { return action_; }
  BT::NodeStatus tick() override
  {
    context_.rule = name();
    context_.action = action_;
    return BT::NodeStatus::SUCCESS;
  }
private:
  Context& context_;
  std::string action_;
};

inline void register_rule_nodes(BT::BehaviorTreeFactory& factory, Context& context)
{
  // A separate factory: none of the match, motion or aim nodes exist here, so
  // BT.CPP's XML check rejects them in a rules file.
  factory.registerBuilder<CompareStatNode>("CompareStat", [&context](const std::string& name,
    const BT::NodeConfiguration& config) { return std::make_unique<CompareStatNode>(name, config, context); });
  factory.registerBuilder<DecideNode>("Decide", [&context](const std::string& name,
    const BT::NodeConfiguration& config) { return std::make_unique<DecideNode>(name, config, context); });
}

// Rule := Decide | WhileDoElse(Condition, Decide, Rule)
// Condition := CompareStat | Sequence(CompareStat...)
// The first box whose condition holds decides; the chain ends in a default
// Decide, so every tick produces one action. Every node is synchronous.
inline void check_rule(const BT::TreeNode* node, const std::set<std::string>& actions, int box = 1)
{
  auto decide = [&actions](const BT::TreeNode* leaf) {
    const auto* found = dynamic_cast<const DecideNode*>(leaf);
    if (!found) throw BT::RuntimeError("rules: box ", leaf->name(), " must end in Decide");
    if (!actions.count(found->action()))
      throw BT::RuntimeError("rules: box ", leaf->name(), " chooses unknown action ", found->action());
  };
  if (box > 64) throw BT::RuntimeError("rules: more than 64 boxes");
  if (node->registrationName() == "Decide") return decide(node);
  const auto* chain = dynamic_cast<const BT::ControlNode*>(node);
  if (node->registrationName() != "WhileDoElse" || !chain || chain->children().size() != 3)
    throw BT::RuntimeError("rules: ", node->name(), " must be a WhileDoElse box or the final Decide");
  const auto* condition = chain->children()[0];
  if (condition->registrationName() == "Sequence") {
    const auto& terms = static_cast<const BT::ControlNode*>(condition)->children();
    if (terms.empty()) throw BT::RuntimeError("rules: box ", node->name(), " has no condition");
    for (const auto* term : terms)
      if (term->registrationName() != "CompareStat")
        throw BT::RuntimeError("rules: box ", node->name(), " may AND only CompareStat conditions");
  } else if (condition->registrationName() != "CompareStat") {
    throw BT::RuntimeError("rules: box ", node->name(), " condition must be CompareStat or Sequence");
  }
  decide(chain->children()[1]);
  check_rule(chain->children()[2], actions, box + 1);
}

// Load a rules document. It must define only BehaviorTree "Rules" in the
// shape above; anything else is rejected here, before it can be ticked.
inline BT::Tree load_rules(BT::BehaviorTreeFactory& factory, const std::string& text,
                           const std::set<std::string>& actions)
{
  // XML forbids whitespace or entities in a tag name, so this finds every
  // SubTree, SubTreePlus and include element. BT.CPP v3 has no recursion check:
  // a rules tree that called itself would overflow the stack while loading.
  for (const char* tag : {"<SubTree", "<include"})
    if (text.find(tag) != std::string::npos)
      throw BT::RuntimeError("rules: ", tag + 1, " is not allowed in a rules file");
  BT::XMLParser parser(factory);
  parser.loadFromText(text, false);
  const auto trees = parser.registeredBehaviorTrees();
  if (trees.size() != 1 || trees.front() != "Rules")
    throw BT::RuntimeError("rules: the file must define exactly one BehaviorTree, ID Rules");
  auto tree = parser.instantiateTree(BT::Blackboard::create(), "Rules");
  check_rule(tree.rootNode(), actions);
  return tree;
}

// The actions the match tree dispatches with ActionIs. Rules may choose only these.
inline std::set<std::string> rule_actions(const BT::Tree& tree)
{
  std::set<std::string> actions;
  for (const auto& node : tree.nodes)
    if (node->registrationName() == "ActionIs") actions.insert(literal_port(*node, "action"));
  return actions;
}

inline bool evaluates_rules(const BT::Tree& tree)
{
  for (const auto& node : tree.nodes)
    if (node->registrationName() == "EvaluateRules") return true;
  return false;
}

// The rules that EvaluateRules ticks, with live replacement. replace() loads
// and checks a whole document before it swaps; a rejected document leaves the
// running rules untouched. The match tree keeps running across a swap, so its
// Nav2 goal changes only if the new rules choose a different action; then the
// RuleAction branch change cancels the old goal through the action lane.
// The rules tree is synchronous and idle between ticks: call replace() only
// between ticks, on the thread that ticks the match tree.
class RuleSet
{
public:
  RuleSet(BT::BehaviorTreeFactory& factory, std::set<std::string> actions, const std::string& text, bool live)
  : factory_(factory), actions_(std::move(actions)), tree_(load_rules(factory_, text, actions_)), text_(text),
    live_(live) {}
  // Returns false for a document identical to the live one: nothing changes.
  // base_revision >= 0 rejects the document if another replacement came first.
  bool replace(const std::string& text, long base_revision = -1)
  {
    if (text == text_) return false;
    if (base_revision >= 0 && base_revision != revision_)
      throw BT::RuntimeError("rules changed: the live revision is ", std::to_string(revision_));
    auto tree = load_rules(factory_, text, actions_);
    tree_ = std::move(tree);
    text_ = text;
    live_ = true;
    ++revision_;
    return true;
  }
  BT::Tree& tree() { return tree_; }
  const std::string& text() const { return text_; }
  long revision() const { return revision_; }
  bool live() const { return live_; }
private:
  BT::BehaviorTreeFactory& factory_;
  std::set<std::string> actions_;
  BT::Tree tree_;
  std::string text_;
  bool live_;
  long revision_ = 0;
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
  factory.registerSimpleAction("EvaluateRules", [&context](BT::TreeNode&) {
    // Synchronous: a rules tree has only conditions and Decide leaves.
    if (!context.rules) throw BT::RuntimeError("EvaluateRules: no rules are loaded");
    context.rule.clear();
    context.action.clear();
    return result(context.rules->tickRoot() == NodeStatus::SUCCESS && !context.action.empty());
  });
  factory.registerSimpleCondition("ActionIs", [&context](BT::TreeNode& node) {
    return result(context.action == input<std::string>(node, "action"));
  }, {BT::InputPort<std::string>("action")});
  factory.registerSimpleAction("Stop", [&context](BT::TreeNode& node) {
    context.stop();
    context.mission = input<std::string>(node, "mission");
    context.mode = "stopped";
    context.goal.clear();
    context.rule.clear();
    context.action.clear();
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
