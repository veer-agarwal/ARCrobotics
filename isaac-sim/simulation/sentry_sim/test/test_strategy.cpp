// Execute the real XML with BehaviorTree.CPP and deterministic fake actions.
// No ROS graph, Docker, timers or simulated robot are required for these checks.
//   test_strategy <sentry_match.xml> <sentry_rules.xml> <fixtures/sentry_match_before_rules.xml>
#include "sentry_sim/strategy.hpp"
#include <cstdint>
#include <fstream>
#include <iostream>
#include <iterator>
#include <sstream>
#include <vector>

using namespace arc_strategy;
void require(bool value, const std::string& message)
{
  if (!value) throw std::runtime_error(message);
}
std::string read_file(const char* path)
{
  std::ifstream file(path);
  require(static_cast<bool>(file), std::string("file not found: ") + path);
  return std::string((std::istreambuf_iterator<char>(file)), {});
}
struct Fixture
{
  Context ctx;
  std::vector<std::shared_ptr<Motion>> requests;
  int aim_commands = 0;
  // Set if a goal is submitted while an earlier goal is neither canceled nor
  // finished: the halt-before-start order that the action lane relies on.
  bool overlapped = false;
  BT::BehaviorTreeFactory factory, rules_factory;
  BT::Tree tree;
  std::unique_ptr<RuleSet> rules;
  // Rules are loaded the same way sentry_tree loads them. A match tree
  // without EvaluateRules (the pre-rules fixture) ignores the rules text.
  explicit Fixture(const std::string& xml, const std::string& rules_xml = "")
  {
    ctx.now = ctx.sim_time = ctx.clock_received = ctx.game_received = ctx.robot_received = 10;
    ctx.game_sources = ctx.robot_sources = ctx.mission_sources = 1;
    ctx.hp = kSentryMaxHp;
    ctx.remaining = 180;
    ctx.submit = [this](std::shared_ptr<Motion> op) {
      for (const auto& old : requests)
        if (!old->cancel && (old->progress == Progress::Pending || old->progress == Progress::Running))
          overlapped = true;
      requests.push_back(op);
    };
    ctx.stop = [this]() { for (auto& op : requests) op->cancel = true; };
    ctx.aim = [this](double, double) { ++aim_commands; };
    register_nodes(factory, ctx);
    register_rule_nodes(rules_factory, ctx);
    tree = factory.createTreeFromText(xml);
    if (evaluates_rules(tree)) {
      rules = std::make_unique<RuleSet>(rules_factory, rule_actions(tree), rules_xml, false);
      ctx.rules = &rules->tree();
    }
  }
  void set_ammo(int value, int sources = 1)
  {
    ctx.ammo = value;
    ctx.ammo_received = ctx.now;
    ctx.ammo_sources = sources;
  }
  void tick(bool heartbeat = true)
  {
    ctx.now += 0.1;
    ctx.sim_time += 0.1;
    if (heartbeat) ctx.game_received = ctx.robot_received = ctx.clock_received = ctx.now;
    const auto state = tree.tickRoot();
    if (state == BT::NodeStatus::FAILURE) {
      ctx.action_fault = true;
      tree.haltTree();
    }
  }
};

// Everything a parity comparison can observe, except the rule telemetry that
// only the rules tree produces.
std::string observable(const Fixture& f)
{
  std::ostringstream out;
  out << f.ctx.mission << '|' << f.ctx.mode << '|' << f.ctx.goal << '|' << f.ctx.detail << '|'
      << f.ctx.action_fault << '|' << f.aim_commands << '|' << f.requests.size();
  for (const auto& op : f.requests)
    out << '|' << op->kind << ',' << op->goal << ',' << op->mode << ',' << op->frame << ',' << op->x << ','
        << op->y << ',' << op->yaw << ',' << op->timeout << ',' << op->cancel << ','
        << static_cast<int>(op->progress);
  return out.str();
}

// Small "box" helpers for rule scenarios. Actions are those of sentry_match.xml.
std::string rules_doc(const std::string& chain)
{
  return "<root main_tree_to_execute=\"Rules\"><BehaviorTree ID=\"Rules\">" + chain +
         "</BehaviorTree></root>";
}
std::string box(const std::string& name, const std::string& condition, const std::string& action,
                const std::string& next)
{
  return "<WhileDoElse name=\"" + name + "\">" + condition + "<Decide name=\"" + name + "\" action=\"" +
         action + "\"/>" + next + "</WhileDoElse>";
}
std::string compare(const std::string& stat, const std::string& op, const std::string& value)
{
  return "<CompareStat subject=\"self\" stat=\"" + stat + "\" op=\"" + op + "\" value=\"" + value + "\"/>";
}
std::string otherwise(const std::string& action)
{
  return "<Decide name=\"Default\" action=\"" + action + "\"/>";
}

void parity(const std::string& before, const std::string& xml, const std::string& rules)
{
  // Every HP and boundary heat value, both teams: the first decision and goal.
  for (bool blue : {false, true})
    for (int heat : {0, 100, 349, 350, 351, 400, 65535})
      for (int hp = 0; hp <= kSentryMaxHp; ++hp) {
        Fixture a(before), b(xml, rules);
        for (auto* f : {&a, &b}) {
          f->ctx.game_progress = 4;
          f->ctx.blue = blue;
          f->ctx.hp = hp;
          f->ctx.heat = heat;
          f->tick();
          f->tick();
        }
        require(observable(a) == observable(b), "parity: first decision differs at hp " +
                std::to_string(hp) + " heat " + std::to_string(heat) + "\n" + observable(a) + "\n" +
                observable(b));
      }
  // A long deterministic sequence of input changes, action results and faults.
  Fixture a(before), b(xml, rules);
  std::uint32_t seed = 12345;
  auto next = [&seed](std::uint32_t range) {
    seed = seed * 1664525u + 1013904223u;
    return (seed >> 8) % range;
  };
  const int hps[] = {0, 100, 251, 252, 253, kSentryMaxHp};
  const int heats[] = {0, 349, 350, 351, 400};
  const int phases[] = {0, 4, 4, 4, 4, 5};
  const int remaining[] = {0, 180, 300, 301};
  int silent = 0;
  for (int step = 0; step < 6000; ++step) {
    const auto roll = next(100);
    const auto pick = next(1000);
    for (auto* f : {&a, &b}) {
      if (roll < 6) f->ctx.hp = hps[pick % 6];
      else if (roll < 10) f->ctx.heat = heats[pick % 5];
      else if (roll < 12) f->ctx.game_progress = phases[pick % 6];
      else if (roll < 13) f->ctx.remaining = remaining[pick % 4];
      else if (roll < 14) f->ctx.blue = !f->ctx.blue;
      else if (roll < 15) f->ctx.mission_sources = f->ctx.mission_sources == 1 ? 2 : 1;
      else if (roll < 30 && !f->requests.empty()) {
        // Same request index and result in both fixtures; results can arrive
        // for canceled requests too, as they can from a real transport.
        auto& op = f->requests[pick % f->requests.size()];
        if (op->progress == Progress::Pending || op->progress == Progress::Running)
          op->progress = pick % 23 == 0 ? Progress::Failed : Progress::Succeeded;
      }
    }
    if (roll == 99) silent = 20;  // more than the 1.5 s referee timeout
    const bool heartbeat = silent == 0;
    if (silent > 0) --silent;
    a.tick(heartbeat);
    b.tick(heartbeat);
    require(observable(a) == observable(b), "parity: sequence differs at step " + std::to_string(step) +
            "\n" + observable(a) + "\n" + observable(b));
  }
}

void rule_scenarios(const std::string& xml)
{
  // Each comparison at its boundary: the box holds position, otherwise patrol.
  struct Case { const char* op; bool at49, at50, at51; };
  for (const auto& c : {Case{"lt", true, false, false}, Case{"le", true, true, false},
                        Case{"eq", false, true, false}, Case{"ge", false, true, true},
                        Case{"gt", false, false, true}}) {
    int hp = 49;
    for (bool expected : {c.at49, c.at50, c.at51}) {
      Fixture f(xml, rules_doc(box("Box", compare("hp", c.op, "50"), "hold_position", otherwise("patrol"))));
      f.ctx.game_progress = 4;
      f.ctx.hp = hp;
      f.tick();
      require((f.ctx.action == "hold_position") == expected,
              std::string("CompareStat ") + c.op + " 50 is wrong at HP " + std::to_string(hp));
      require(f.ctx.rule == (expected ? "Box" : "Default"), "rule telemetry must name the deciding box");
      ++hp;
    }
  }
  // AND of two conditions; an unknown or ambiguous ammo value never matches.
  {
    const auto both = std::string("<Sequence>") + compare("hp", "ge", "50") + compare("ammo", "ge", "50") +
                      "</Sequence>";
    Fixture f(xml, rules_doc(box("Push", both, "patrol", otherwise("retreat_home"))));
    f.ctx.game_progress = 4;
    f.tick();
    require(f.ctx.mission == "RECOVER_HOME", "unknown ammo must not satisfy an ammo condition");
    f.set_ammo(60);
    f.tick();
    require(f.ctx.mission == "APPROACH_OBJECTIVE" && f.ctx.rule == "Push", "HP and ammo must AND");
    f.ctx.hp = 49;
    f.tick();
    require(f.ctx.mission == "RECOVER_HOME", "one false condition must fail the box");
    f.ctx.hp = 100;
    f.set_ammo(60, 2);
    f.tick();
    require(f.ctx.mission == "RECOVER_HOME", "duplicate ammo publishers must make ammo unknown");
    f.set_ammo(49);
    f.tick();
    require(f.ctx.mission == "RECOVER_HOME", "ammo below the threshold must fail the box");
  }
  // The top box wins; a lower box that also matches does not decide.
  {
    const auto chain = box("Retreat first", compare("hp", "lt", "80"), "retreat_home",
                           box("Hold second", compare("hp", "lt", "50"), "hold_position", otherwise("patrol")));
    Fixture f(xml, rules_doc(chain));
    f.ctx.game_progress = 4;
    f.ctx.hp = 40;
    f.tick();
    require(f.ctx.rule == "Retreat first" && f.ctx.mission == "RECOVER_HOME", "first matching box must win");
  }
  // Hold position cancels the patrol goal, sends nothing, and patrol resumes.
  {
    Fixture f(xml, rules_doc(box("Hold", compare("heat", "ge", "100"), "hold_position", otherwise("patrol"))));
    f.ctx.game_progress = 4;
    f.tick();
    auto patrol = f.requests.back();
    f.ctx.heat = 100;
    f.tick();
    const auto count = f.requests.size();
    f.tick();
    require(patrol->cancel && f.requests.size() == count, "hold must cancel motion and send no goal");
    require(f.ctx.mission == "HOLD_POSITION" && f.ctx.mode == "holding" &&
            f.ctx.detail == "holding current position", "hold must report its own state");
    f.ctx.heat = 99;
    f.tick();
    require(f.ctx.mission == "APPROACH_OBJECTIVE" && f.requests.size() == count + 1, "patrol must resume");
  }
  // Leaving the healthy branch clears the rule telemetry.
  {
    Fixture f(xml, rules_doc(otherwise("patrol")));
    f.ctx.game_progress = 4;
    f.tick();
    require(f.ctx.rule == "Default" && f.ctx.action == "patrol", "a lone Decide must be valid rules");
    f.ctx.game_progress = 0;
    f.tick();
    require(f.ctx.mission == "STANDBY" && f.ctx.rule.empty() && f.ctx.action.empty(),
            "stopping must clear the rule telemetry");
  }
}

// Live replacement keeps the match tree running. The goal changes only when the
// newly chosen action differs, and the old goal is canceled before the new one.
void live_reload(const std::string& xml, const std::string& rules)
{
  const auto patrol = rules_doc(otherwise("patrol"));
  const auto renamed = rules_doc("<Decide name=\"Renamed\" action=\"patrol\"/>");
  const auto hold = rules_doc(otherwise("hold_position"));
  const auto retreat = rules_doc(otherwise("retreat_home"));
  {
    Fixture f(xml, rules);
    f.ctx.game_progress = 4;
    f.tick();
    f.requests.back()->progress = Progress::Succeeded;
    f.tick();
    f.requests.back()->progress = Progress::Succeeded;
    f.tick();
    require(f.requests.back()->goal == "patrol_1", "setup must reach the second patrol goal");
    const auto count = f.requests.size();
    require(f.rules->replace(patrol) && f.rules->revision() == 1 && f.rules->live(), "replace must apply");
    f.tick();
    require(f.requests.size() == count && !f.requests.back()->cancel,
            "same action must keep the current goal and patrol position");
    require(f.rules->replace(renamed) && f.rules->revision() == 2, "a renamed box is a change");
    f.tick();
    require(f.ctx.rule == "Renamed" && f.requests.size() == count && !f.requests.back()->cancel,
            "a new box name with the same action must not touch the goal");
    require(!f.rules->replace(renamed) && f.rules->revision() == 2, "identical rules must be a no-op");
    require(f.rules->replace(retreat), "action change must apply");
    f.tick();
    require(f.requests[count - 1]->cancel && f.requests.size() == count + 1 &&
            f.requests.back()->goal == "home_red" && !f.overlapped,
            "action change must cancel the patrol goal before the home goal");
    require(f.ctx.mission == "RECOVER_HOME" && f.ctx.rule == "Default", "telemetry must follow the new rules");
  }
  {
    // A rejected document and a stale base revision leave the live rules running.
    Fixture f(xml, rules);
    f.ctx.game_progress = 4;
    f.tick();
    const auto goal = f.requests.back();
    std::string error;
    try { f.rules->replace(rules_doc(box("B", compare("hp", "lt", "401"), "hold_position", otherwise("patrol")))); }
    catch (const std::exception& caught) { error = caught.what(); }
    require(error.find("from 0 to 400") != std::string::npos && f.rules->revision() == 0 &&
            !f.rules->live(), "an invalid document must be rejected with its reason");
    f.tick();
    require(!goal->cancel && f.ctx.rule == "Default", "a rejected document must not change the decision");
    require(f.rules->replace(hold, 0), "the current base revision must be accepted");
    error.clear();
    try { f.rules->replace(retreat, 0); }
    catch (const std::exception& caught) { error = caught.what(); }
    require(error.find("rules changed") != std::string::npos && f.rules->revision() == 1,
            "a stale base revision must be rejected");
    require(!f.rules->replace(hold, 0), "identical rules are a no-op even with a stale base");
    f.tick();
    require(goal->cancel && f.ctx.mission == "HOLD_POSITION" && f.requests.size() == 1, "hold must apply");
  }
  {
    // Replacement during standby and during a latched action fault.
    Fixture f(xml, rules);
    f.tick();
    require(f.rules->replace(hold), "replace in standby");
    f.tick();
    require(f.ctx.mission == "STANDBY" && f.requests.empty(), "standby must stay stopped after a replace");
    f.ctx.game_progress = 4;
    f.tick();
    require(f.ctx.mission == "HOLD_POSITION" && f.requests.empty(), "the new rules apply when the match starts");
    require(f.rules->replace(patrol), "replace to patrol");
    f.tick();
    f.requests.back()->progress = Progress::Failed;
    f.tick();
    f.tick();
    require(f.ctx.mission == "FAULT_ACTION", "setup must latch an action fault");
    require(f.rules->replace(retreat), "replace during a fault");
    f.tick();
    const auto count = f.requests.size();
    f.tick();
    require(f.ctx.mission == "FAULT_ACTION" && f.requests.size() == count,
            "a replacement must not clear the action-fault latch");
  }
}

void rule_rejections(const std::string& xml)
{
  // Real HP: 400 is the top of the scale, and a file from the 0-100 days is recognized.
  require(kSentryMaxHp == 400, "the Sentry's HP scale is 0-400");
  require(says_old_hp_scale("CompareStat: subject self; stat hp (0-100), heat") &&
          !says_old_hp_scale("CompareStat: subject self; stat hp (0-400, real HP), heat"),
          "rules files from the 0-100 HP scale must be recognized");
  Context ctx;
  BT::BehaviorTreeFactory factory, rules_factory;
  register_nodes(factory, ctx);
  register_rule_nodes(rules_factory, ctx);
  auto match = factory.createTreeFromText(xml);
  const auto actions = rule_actions(match);
  require(actions == std::set<std::string>{"hold_position", "patrol", "retreat_home"},
          "sentry_match.xml must dispatch patrol, retreat_home and hold_position");
  const auto patrol = otherwise("patrol");
  struct Bad { std::string reason, doc, expected; };
  const std::vector<Bad> bad = {
    {"non-self subject", rules_doc(box("B", "<CompareStat subject=\"ally\" stat=\"hp\" op=\"lt\" value=\"5\"/>",
      "patrol", patrol)), "has no simulation source"},
    {"points", rules_doc(box("B", compare("points", "lt", "5"), "patrol", patrol)), "not wired"},
    {"being hit", rules_doc(box("B", compare("attacked", "eq", "1"), "patrol", patrol)), "not wired"},
    {"time left", rules_doc(box("B", compare("time_left", "lt", "60"), "patrol", patrol)), "not wired"},
    {"unknown stat", rules_doc(box("B", compare("speed", "lt", "5"), "patrol", patrol)), "unknown stat"},
    {"unknown op", rules_doc(box("B", compare("hp", "lte", "5"), "patrol", patrol)), "op must be"},
    {"fraction", rules_doc(box("B", compare("hp", "lt", "62.5"), "patrol", patrol)), "whole number"},
    {"negative", rules_doc(box("B", compare("hp", "lt", "-1"), "patrol", patrol)), "whole number"},
    {"above the HP scale", rules_doc(box("B", compare("hp", "lt", "401"), "patrol", patrol)), "from 0 to 400"},
    {"heat range", rules_doc(box("B", compare("heat", "lt", "65536"), "patrol", patrol)), "from 0 to 65535"},
    {"blackboard value", rules_doc(box("B", compare("hp", "lt", "{x}"), "patrol", patrol)), "literal"},
    {"missing value", rules_doc(box("B", "<CompareStat stat=\"hp\" op=\"lt\"/>", "patrol", patrol)), "missing value"},
    {"unknown action", rules_doc(box("B", compare("hp", "lt", "5"), "attack", patrol)), "unknown action"},
    {"missing action", rules_doc("<Decide name=\"D\"/>"), "missing action"},
    {"self recursion", rules_doc(box("B", compare("hp", "lt", "5"), "patrol", "<SubTree ID=\"Rules\"/>")),
      "SubTree is not allowed"},
    {"motion in rules", rules_doc("<Navigate goal=\"x\"/>"), ""},
    {"stop in rules", rules_doc("<Stop mission=\"STANDBY\"/>"), ""},
    {"other control", rules_doc("<Fallback>" + patrol + "</Fallback>"), "must be a WhileDoElse box"},
    {"no Decide in box", rules_doc("<WhileDoElse name=\"B\">" + compare("hp", "lt", "5") + compare("hp", "lt", "6") +
      patrol + "</WhileDoElse>"), "must end in Decide"},
    {"no default", rules_doc(box("B", compare("hp", "lt", "5"), "patrol", compare("hp", "lt", "6"))),
      "must be a WhileDoElse box"},
    {"Decide in condition", rules_doc(box("B", "<Sequence>" + compare("hp", "lt", "5") + patrol + "</Sequence>",
      "patrol", patrol)), "may AND only"},
    {"two trees", "<root main_tree_to_execute=\"Rules\"><BehaviorTree ID=\"Rules\">" + patrol +
      "</BehaviorTree><BehaviorTree ID=\"Extra\">" + patrol + "</BehaviorTree></root>", "exactly one"},
    {"wrong ID", "<root><BehaviorTree ID=\"Policy\">" + patrol + "</BehaviorTree></root>", "exactly one"},
    {"include", "<root><include path=\"other.xml\"/><BehaviorTree ID=\"Rules\">" + patrol +
      "</BehaviorTree></root>", "include is not allowed"},
  };
  for (const auto& item : bad) {
    std::string error;
    try {
      load_rules(rules_factory, item.doc, actions);
    } catch (const std::exception& caught) {
      error = caught.what();
    }
    require(!error.empty(), "rules must reject " + item.reason);
    require(error.find(item.expected) != std::string::npos,
            "rules rejection for " + item.reason + " has the wrong reason: " + error);
  }
  bool missing = false;
  try {
    Context bare;
    BT::BehaviorTreeFactory plain;
    register_nodes(plain, bare);
    auto tree = plain.createTreeFromText(xml);
    bare.game_received = bare.robot_received = bare.clock_received = bare.now = 1;
    bare.game_sources = bare.robot_sources = bare.mission_sources = 1;
    bare.game_progress = 4;
    tree.tickRoot();
  } catch (const std::exception& caught) {
    missing = std::string(caught.what()).find("no rules are loaded") != std::string::npos;
  }
  require(missing, "EvaluateRules without loaded rules must fail loudly");
}

int main(int argc, char** argv)
{
  try {
    require(argc == 4, "pass sentry_match.xml, sentry_rules.xml and the pre-rules fixture");
    const auto xml = read_file(argv[1]);
    const auto rules = read_file(argv[2]);
    const auto before = read_file(argv[3]);
    int checks = 0;
    {
      Fixture f(xml, rules);
      f.ctx.game_received = -1;
      f.tick(false);
      require(f.ctx.mission == "WAITING_FOR_STATE" && f.requests.empty(), "missing referee must stop");
      f.tick();
      require(f.ctx.mission == "STANDBY" && f.requests.empty(), "idle must not send goals");
      f.ctx.game_progress = 4;
      f.tick();
      require(f.ctx.mission == "APPROACH_OBJECTIVE" && f.requests.size() == 1, "healthy match must patrol");
      require(f.requests.back()->goal == "patrol_0", "first patrol pose must come from XML");
      require(f.aim_commands > 0, "patrol must scan concurrently");
      require(f.ctx.rule == "Default" && f.ctx.action == "patrol", "default rule must choose patrol");
      ++checks;
    }
    for (bool blue : {false, true}) {
      Fixture f(xml, rules);
      f.ctx.game_progress = 4;
      f.tick();
      auto old = f.requests.back();
      f.ctx.blue = blue;
      f.ctx.hp = 62;
      f.tick();
      require(old->cancel, "health priority must halt patrol immediately");
      require(f.ctx.mission == "RECOVER_HOME", "low HP must retreat");
      require(f.ctx.rule == "Low health retreat", "low HP rule must report its name");
      auto home = f.requests.back();
      require(home->goal == (blue ? "home_blue" : "home_red"), "retreat must select referee team");
      home->progress = Progress::Succeeded;
      f.tick();
      const auto count = f.requests.size();
      f.tick();
      require(f.ctx.mode == "holding" && f.requests.size() == count, "home must hold without resending");
      f.ctx.hp = 252;
      f.tick();
      require(f.ctx.mission == "APPROACH_OBJECTIVE", "HP threshold boundary must resume patrol");
      ++checks;
    }
    {
      Fixture f(xml, rules);
      f.ctx.game_progress = 4;
      f.ctx.heat = 350;
      f.tick();
      require(f.ctx.mission == "APPROACH_OBJECTIVE", "heat threshold boundary must be healthy");
      f.ctx.heat = 351;
      f.tick();
      require(f.ctx.mission == "RECOVER_HOME" && f.ctx.rule == "Overheat retreat", "overheat must interrupt patrol");
      ++checks;
    }
    for (const auto fault : {"stale", "clock", "duplicate", "missing_source"}) {
      Fixture f(xml, rules);
      f.ctx.game_progress = 4;
      f.tick();
      auto pending = f.requests.back();
      if (std::string(fault) == "stale") f.ctx.game_received = 0;
      if (std::string(fault) == "clock") f.ctx.clock_received = 0;
      if (std::string(fault) == "duplicate") f.ctx.mission_sources = 2;
      if (std::string(fault) == "missing_source") f.ctx.robot_sources = 0;
      f.tick(false);
      require(pending->cancel && f.ctx.mode == "stopped", "input fault must halt in-flight action");
      require(f.ctx.mission == (std::string(fault) == "duplicate" ? "FAULT_DUPLICATE_SOURCE" : "FAULT_STALE_STATE"),
              "input fault must publish its specific reason");
      // A transport may accept an old request later. The cancel flag must
      // survive that acceptance so the ROS adapter cancels the late handle.
      pending->progress = Progress::Running;
      require(pending->cancel, "late acceptance must remain canceled");
      ++checks;
    }
    {
      Fixture f(xml, rules);
      f.ctx.game_progress = 4;
      f.tick();
      f.requests.back()->progress = Progress::Succeeded;
      f.tick();
      require(f.requests.back()->kind == "Spin", "XML must sequence arrival before spin");
      f.requests.back()->progress = Progress::Succeeded;
      f.tick();
      require(f.requests.back()->goal == "patrol_1", "XML must sequence spin before next waypoint");
      f.ctx.game_progress = 0;
      f.tick();
      require(f.ctx.mission == "STANDBY" && f.requests.back()->cancel, "match stop must halt navigation");
      ++checks;
    }
    {
      Fixture f(xml, rules);
      f.ctx.game_progress = 4;
      f.tick();
      f.requests.back()->progress = Progress::Failed;
      f.tick();
      f.tick();
      const auto count = f.requests.size();
      f.tick();
      require(f.ctx.mission == "FAULT_ACTION" && f.requests.size() == count, "action failure must latch, not spam retries");
      f.ctx.game_progress = 0;
      f.tick();
      f.ctx.game_progress = 4;
      f.tick();
      require(f.requests.size() == count + 1, "standby then match start must clear action fault");
      ++checks;
    }
    {
      auto changed = rules;
      const std::string threshold = "op=\"lt\" value=\"252\"";
      const auto pos = changed.find(threshold);
      require(pos != std::string::npos, "HP strategy threshold must be in the rules XML");
      changed.replace(pos, threshold.size(), "op=\"le\" value=\"" + std::to_string(kSentryMaxHp) + "\"");
      Fixture f(xml, changed);
      f.ctx.game_progress = 4;
      f.tick();
      require(f.ctx.mission == "RECOVER_HOME", "editing rules XML must change policy without recompilation");
      ++checks;
    }
    bool rejected = false;
    try { Fixture f("<root><BehaviorTree ID=\"Bad\"><UnknownAction/></BehaviorTree></root>"); }
    catch (const std::exception&) { rejected = true; }
    require(rejected, "unregistered XML node must fail startup");
    ++checks;
    parity(before, xml, rules);
    ++checks;
    rule_scenarios(xml);
    ++checks;
    rule_rejections(xml);
    ++checks;
    live_reload(xml, rules);
    ++checks;
    std::cout << "PASS " << checks << " XML strategy scenario groups\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
