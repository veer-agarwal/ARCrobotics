#include "sentry_sim/strategy.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_auto_aim_interfaces/msg/aim_solution.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/action/spin.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rm_decision_interfaces/msg/game_status.hpp>
#include <rm_decision_interfaces/msg/robot_status.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int16.hpp>
#include <chrono>
#include <fstream>
#include <iterator>
#include <sstream>
#include <utility>

namespace arc_strategy
{
using Nav = nav2_msgs::action::NavigateToPose;
using Spin = nav2_msgs::action::Spin;
using NavHandle = rclcpp_action::ClientGoalHandle<Nav>;
using SpinHandle = rclcpp_action::ClientGoalHandle<Spin>;
using Steady = std::chrono::steady_clock;
inline double wall_time()
{
  return std::chrono::duration<double>(Steady::now().time_since_epoch()).count();
}
inline std::string json_quote(const std::string& text)
{
  std::string value = "\"";
  for (const unsigned char c : text) {
    if (c == '\\' || c == '"') { value += '\\'; value += c; }
    else if (c == '\n') value += "\\n";
    else if (c == '\r') value += "\\r";
    else if (c == '\t') value += "\\t";
    else if (c >= 0x20) value += c;
  }
  return value + '"';
}
inline std::string read_text(const std::string& path)
{
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot read " + path);
  return std::string((std::istreambuf_iterator<char>(file)), {});
}

class SentryTree : public rclcpp::Node
{
public:
  SentryTree() : rclcpp::Node("sentry_behavior")
  {
    const auto share = ament_index_cpp::get_package_share_directory("sentry_sim");
    tree_file_ = declare_parameter("tree_file", share + "/behavior_trees/sentry_match.xml");
    source_ = declare_parameter("config_source", tree_file_);
    rules_file_ = declare_parameter("rules_file", share + "/behavior_trees/sentry_rules.xml");
    // Live rule replacement is fixed at launch: a runtime caller cannot enable it.
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    fixed.description = "allow rules_xml to replace the rules while running";
    allow_live_reload_ = declare_parameter("allow_live_reload", false, fixed);
    const auto startup_rules = declare_parameter("rules_xml", std::string());
    declare_parameter("rules_base_revision", -1);
    const bool publish_aim = declare_parameter("publish_aim", true);
    const double tick_hz = declare_parameter("tick_hz", 10.0);
    if (!std::isfinite(tick_hz) || tick_hz < 5.0 || tick_hz > 50.0)
      throw std::runtime_error("tick_hz must be finite and between 5 and 50");
    auto retained = rclcpp::QoS(1).reliable().transient_local();
    mission_pub_ = create_publisher<std_msgs::msg::String>("/mission/state", retained);
    state_pub_ = create_publisher<std_msgs::msg::String>("/behavior/state", retained);
    if (publish_aim)
      aim_pub_ = create_publisher<cv_auto_aim_interfaces::msg::AimSolution>("/aim_solution", 10);
    game_sub_ = create_subscription<rm_decision_interfaces::msg::GameStatus>("/game_status",
      rclcpp::QoS(1).reliable(), [this](rm_decision_interfaces::msg::GameStatus::ConstSharedPtr msg) {
        context_.game_progress = msg->game_progress;
        context_.remaining = msg->stage_remain_time;
        context_.game_received = wall_time();
      });
    robot_sub_ = create_subscription<rm_decision_interfaces::msg::RobotStatus>("/robot_status",
      rclcpp::QoS(1).reliable(), [this](rm_decision_interfaces::msg::RobotStatus::ConstSharedPtr msg) {
        context_.hp = msg->current_hp;
        context_.heat = msg->shooter_heat;
        context_.blue = msg->team_color;
        context_.robot_received = wall_time();
      });
    // The dashboard publishes its manual ammo value retained, on change only.
    ammo_sub_ = create_subscription<std_msgs::msg::UInt16>("/arc/referee/ammo", retained,
      [this](std_msgs::msg::UInt16::ConstSharedPtr msg) {
        context_.ammo = msg->data;
        context_.ammo_received = wall_time();
      });
    nav_ = rclcpp_action::create_client<Nav>(this, "/navigate_to_pose");
    spin_ = rclcpp_action::create_client<Spin>(this, "/spin");
    context_.submit = [this](std::shared_ptr<Motion> motion) {
      // There is one lane across Navigate and Spin. A replacement waits for
      // the previous action's terminal result, including late goal acceptance.
      if (pending_) pending_->progress = Progress::Canceled;
      pending_ = std::move(motion);
      pending_at_ = wall_time();
      if (active_) active_->cancel = true;
    };
    context_.stop = [this]() { stop_motion(); };
    context_.aim = [this](double yaw, double pitch) {
      if (!aim_pub_) return;  // production auto-aim owns Type C in combined mode
      cv_auto_aim_interfaces::msg::AimSolution msg;
      msg.header.stamp = now();
      msg.header.frame_id = "gimbal_inertial";
      msg.has_solution = true;
      msg.output_mode = "absolute";
      msg.yaw = yaw;
      msg.pitch = pitch;
      aim_pub_->publish(msg);
    };
    register_nodes(factory_, context_);
    register_rule_nodes(rules_factory_, context_);
    tree_ = factory_.createTreeFromFile(tree_file_);
    if (evaluates_rules(tree_)) {
      const bool live = !startup_rules.empty();
      if (live) rules_file_.clear();
      rules_ = std::make_unique<RuleSet>(rules_factory_, rule_actions(tree_),
                                         live ? startup_rules : read_text(rules_file_), live);
      context_.rules = &rules_->tree();
      RCLCPP_INFO(get_logger(), "XML rules: %s", live ? "rules_xml parameter" : rules_file_.c_str());
      warn_old_hp_scale(rules_->text());
    } else {
      rules_file_.clear();  // a custom match tree without EvaluateRules
    }
    // Added after every declaration, so it sees only runtime changes.
    parameters_callback_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter>& changed) { return on_parameters(changed); });
    last_clock_ = now().nanoseconds();
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / tick_hz), [this]() { tick(); });
    RCLCPP_INFO(get_logger(), "XML match tree: %s", tree_file_.c_str());
  }

  void shutdown_motion()
  {
    timer_->cancel();
    tree_.haltTree();
    stop_motion();
    pump();
  }

private:
  // rules_xml replaces the live rules; rules_base_revision, set in the same
  // atomic call, rejects the change if another replacement came first. The
  // single-threaded executor runs this between ticks, as RuleSet requires.
  rcl_interfaces::msg::SetParametersResult on_parameters(const std::vector<rclcpp::Parameter>& changed)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    const rclcpp::Parameter* rules = nullptr;
    long base = -1;
    for (const auto& parameter : changed) {
      if (parameter.get_name() == "rules_xml") rules = &parameter;
      if (parameter.get_name() == "rules_base_revision") base = parameter.as_int();
    }
    if (!rules) return result;
    try {
      if (!allow_live_reload_) throw std::runtime_error("live rule reload is disabled (allow_live_reload is false)");
      if (!rules_) throw std::runtime_error("this match tree does not evaluate rules");
      if (rules_->replace(rules->as_string(), base)) {
        result.reason = "applied rules revision " + std::to_string(rules_->revision());
        RCLCPP_INFO(get_logger(), "XML rules revision %ld applied live", rules_->revision());
        warn_old_hp_scale(rules_->text());
      } else {
        result.reason = "identical to the live rules; nothing changed";
      }
    } catch (const std::exception& error) {
      result.successful = false;
      result.reason = error.what();
      RCLCPP_WARN(get_logger(), "Rejected live rules: %s", error.what());
    }
    return result;
  }
  void warn_old_hp_scale(const std::string& text)
  {
    if (arc_strategy::says_old_hp_scale(text))
      RCLCPP_WARN(get_logger(), "These rules say hp is 0-100, but HP is now real HP, 0-%d. Their hp values "
                  "were not converted: hp lt 63 now means below 63 of %d. Multiply them by %d to keep "
                  "their meaning.", arc_strategy::kSentryMaxHp, arc_strategy::kSentryMaxHp,
                  arc_strategy::kSentryMaxHp / 100);
  }
  void stop_motion()
  {
    if (pending_) { pending_->progress = Progress::Canceled; pending_.reset(); }
    if (active_) active_->cancel = true;
  }
  void fault(const std::string& reason)
  {
    context_.action_fault = true;
    context_.detail = reason;
    RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
    if (pending_) { pending_->progress = Progress::Failed; pending_.reset(); }
    if (active_) active_->cancel = true;
  }
  bool terminal(const std::shared_ptr<Motion>& operation) const
  {
    return operation->progress == Progress::Succeeded || operation->progress == Progress::Failed ||
           operation->progress == Progress::Canceled;
  }
  void pump()
  {
    const double wall = wall_time();
    if (pending_ && pending_->cancel) {
      pending_->progress = Progress::Canceled;
      pending_.reset();
    }
    if (active_ && terminal(active_)) {
      active_.reset();
      nav_handle_.reset();
      spin_handle_.reset();
      cancel_at_ = -1;
      cancel_sent_ = false;
      cancel_fault_ = false;
    }
    if (active_) {
      if (!active_->cancel && active_->progress == Progress::Running &&
          context_.sim_time - action_started_sim_ > active_->timeout)
        fault("Nav2 action execution deadline exceeded");
      if (!active_->cancel && active_->progress == Progress::Pending && wall - sent_at_ > 5.0)
        fault("Nav2 goal response deadline exceeded; waiting for terminal acknowledgement");
      if (active_->cancel) {
        if (cancel_at_ < 0) cancel_at_ = wall;
        if (!cancel_sent_) {
          if (nav_handle_) { nav_->async_cancel_goal(nav_handle_); cancel_sent_ = true; }
          if (spin_handle_) { spin_->async_cancel_goal(spin_handle_); cancel_sent_ = true; }
        }
        if (!cancel_fault_ && wall - cancel_at_ > 3.0) {
          cancel_fault_ = true;
          // Never release the lane on a timeout: the old goal might still run.
          fault("Nav2 cancellation unconfirmed; blocking replacement motion");
        }
      }
      return;
    }
    if (!pending_) return;
    if (context_.action_fault) {
      pending_->progress = Progress::Failed;
      pending_.reset();
      return;
    }
    const bool ready = pending_->kind == "Navigate" ? nav_->action_server_is_ready() : spin_->action_server_is_ready();
    if (!ready) {
      if (wall - pending_at_ > 5.0) fault("Nav2 action server unavailable");
      return;
    }
    active_ = std::exchange(pending_, nullptr);
    sent_at_ = wall;
    action_started_sim_ = context_.sim_time;
    auto operation = active_;
    if (operation->kind == "Navigate") {
      Nav::Goal goal;
      goal.pose.header.frame_id = operation->frame;
      goal.pose.header.stamp = now();
      goal.pose.pose.position.x = operation->x;
      goal.pose.pose.position.y = operation->y;
      goal.pose.pose.orientation.z = std::sin(operation->yaw / 2);
      goal.pose.pose.orientation.w = std::cos(operation->yaw / 2);
      auto options = rclcpp_action::Client<Nav>::SendGoalOptions();
      options.goal_response_callback = [this, operation](NavHandle::SharedPtr handle) {
        nav_handle_ = handle;
        accepted(operation, static_cast<bool>(handle));
      };
      options.result_callback = [this, operation](const NavHandle::WrappedResult& result) {
        finished(operation, result.code);
      };
      nav_->async_send_goal(goal, options);
    } else {
      Spin::Goal goal;
      goal.target_yaw = operation->yaw;
      goal.time_allowance = rclcpp::Duration::from_seconds(operation->timeout);
      auto options = rclcpp_action::Client<Spin>::SendGoalOptions();
      options.goal_response_callback = [this, operation](SpinHandle::SharedPtr handle) {
        spin_handle_ = handle;
        accepted(operation, static_cast<bool>(handle));
      };
      options.result_callback = [this, operation](const SpinHandle::WrappedResult& result) {
        finished(operation, result.code);
      };
      spin_->async_send_goal(goal, options);
    }
  }
  void accepted(const std::shared_ptr<Motion>& operation, bool accepted_goal)
  {
    if (!accepted_goal) {
      operation->progress = Progress::Failed;
      fault("Nav2 rejected tree goal " + operation->goal);
    } else {
      operation->progress = Progress::Running;
      if (!operation->cancel) context_.detail = "Nav2 accepted " + operation->goal;
      // A late acceptance of a halted action must still be canceled.
      pump();
    }
  }
  void finished(const std::shared_ptr<Motion>& operation, rclcpp_action::ResultCode code)
  {
    if (operation->cancel) operation->progress = Progress::Canceled;
    else if (code == rclcpp_action::ResultCode::SUCCEEDED) operation->progress = Progress::Succeeded;
    else {
      operation->progress = Progress::Failed;
      fault("Nav2 tree action failed: " + operation->goal);
    }
  }
  void tick()
  {
    try {
      context_.now = wall_time();
      const auto clock = now().nanoseconds();
      if (clock != last_clock_) { context_.clock_received = context_.now; last_clock_ = clock; }
      context_.sim_time = clock * 1e-9;
      context_.game_sources = static_cast<int>(get_publishers_info_by_topic("/game_status").size());
      context_.robot_sources = static_cast<int>(get_publishers_info_by_topic("/robot_status").size());
      context_.mission_sources = static_cast<int>(get_publishers_info_by_topic("/mission/state").size());
      context_.ammo_sources = static_cast<int>(get_publishers_info_by_topic("/arc/referee/ammo").size());
      const auto status = tree_.tickRoot();
      if (status == BT::NodeStatus::FAILURE) {
        fault("XML strategy branch failed");
        tree_.haltTree();
        context_.mission = "FAULT_ACTION";
        context_.mode = "stopped";
        context_.goal.clear();
        context_.rule.clear();
        context_.action.clear();
      }
      pump();
      publish_state();
    } catch (const std::exception& error) {
      // Invalid XML ports and transport errors stop the whole simulated stack
      // via launch on_exit, rather than leaving an uncontrolled goal running.
      tree_.haltTree();
      stop_motion();
      pump();
      RCLCPP_FATAL(get_logger(), "XML strategy exception: %s", error.what());
      throw;
    }
  }
  void publish_state()
  {
    if (last_mission_ != context_.mission) {
      std_msgs::msg::String msg;
      msg.data = context_.mission;
      mission_pub_->publish(msg);
      last_mission_ = msg.data;
      RCLCPP_INFO(get_logger(), "XML mission state: %s", msg.data.c_str());
    }
    std::ostringstream nodes;
    bool first = true;
    BT::applyRecursiveVisitor(tree_.rootNode(), [&](BT::TreeNode* node) {
      if (node->status() != BT::NodeStatus::RUNNING) return;
      if (!first) nodes << ',';
      first = false;
      nodes << json_quote(node->name());
    });
    auto optional = [](const std::string& text) { return text.empty() ? std::string("null") : json_quote(text); };
    std::ostringstream data;
    data << "{\"mission\":" << json_quote(context_.mission) << ",\"mode\":" << json_quote(context_.mode)
         << ",\"goal\":" << optional(context_.goal)
         << ",\"rule\":" << optional(context_.rule) << ",\"action\":" << optional(context_.action)
         << ",\"rules\":" << optional(rules_file_)
         << ",\"rules_source\":" << (!rules_ ? "null" : rules_->live() ? "\"live\"" : "\"file\"")
         << ",\"rules_revision\":" << (rules_ ? std::to_string(rules_->revision()) : std::string("null"))
         << ",\"ammo\":" << (context_.ammo_known() ? std::to_string(context_.ammo) : std::string("null"))
         << ",\"config\":" << json_quote(source_) << ",\"tree\":" << json_quote(tree_file_)
         << ",\"engine\":\"BehaviorTree.CPP\",\"detail\":" << json_quote(context_.detail)
         << ",\"active_nodes\":[" << nodes.str() << "]}";
    if (data.str() != last_state_ || context_.now - last_published_ >= 1.0) {
      std_msgs::msg::String msg;
      last_state_ = msg.data = data.str();
      state_pub_->publish(msg);
      last_published_ = context_.now;
    }
  }
  Context context_;
  BT::BehaviorTreeFactory factory_, rules_factory_;
  BT::Tree tree_;
  std::unique_ptr<RuleSet> rules_;  // context_.rules points into it
  bool allow_live_reload_ = false;
  OnSetParametersCallbackHandle::SharedPtr parameters_callback_;
  std::string tree_file_, source_, rules_file_, last_mission_, last_state_;
  double last_published_ = -1, pending_at_ = 0, sent_at_ = 0, action_started_sim_ = 0, cancel_at_ = -1;
  int64_t last_clock_ = 0;
  bool cancel_sent_ = false, cancel_fault_ = false;
  std::shared_ptr<Motion> active_, pending_;
  NavHandle::SharedPtr nav_handle_;
  SpinHandle::SharedPtr spin_handle_;
  rclcpp_action::Client<Nav>::SharedPtr nav_;
  rclcpp_action::Client<Spin>::SharedPtr spin_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mission_pub_, state_pub_;
  rclcpp::Publisher<cv_auto_aim_interfaces::msg::AimSolution>::SharedPtr aim_pub_;
  rclcpp::Subscription<rm_decision_interfaces::msg::GameStatus>::SharedPtr game_sub_;
  rclcpp::Subscription<rm_decision_interfaces::msg::RobotStatus>::SharedPtr robot_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt16>::SharedPtr ammo_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace arc_strategy

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  std::shared_ptr<arc_strategy::SentryTree> node;
  try {
    node = std::make_shared<arc_strategy::SentryTree>();
    rclcpp::spin(node);
    node->shutdown_motion();
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("sentry_behavior"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
