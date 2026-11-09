// Execute the real XML with BehaviorTree.CPP and deterministic fake actions.
// No ROS graph, Docker, timers or simulated robot are required for these checks.
#include "sentry_sim/strategy.hpp"
#include <fstream>
#include <iostream>
#include <iterator>
#include <vector>

using namespace arc_strategy;
void require(bool value, const char* message)
{
  if (!value) throw std::runtime_error(message);
}
struct Fixture
{
  Context ctx;
  std::vector<std::shared_ptr<Motion>> requests;
  int aim_commands = 0;
  BT::BehaviorTreeFactory factory;
  BT::Tree tree;
  explicit Fixture(const std::string& xml)
  {
    ctx.now = ctx.sim_time = ctx.clock_received = ctx.game_received = ctx.robot_received = 10;
    ctx.game_sources = ctx.robot_sources = ctx.mission_sources = 1;
    ctx.hp = 100;
    ctx.remaining = 180;
    ctx.submit = [this](std::shared_ptr<Motion> op) { requests.push_back(op); };
    ctx.stop = [this]() { for (auto& op : requests) op->cancel = true; };
    ctx.aim = [this](double, double) { ++aim_commands; };
    register_nodes(factory, ctx);
    tree = factory.createTreeFromText(xml);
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

int main(int argc, char** argv)
{
  try {
    require(argc == 2, "pass the strategy XML filename");
    std::ifstream file(argv[1]);
    require(static_cast<bool>(file), "strategy XML not found");
    const std::string xml((std::istreambuf_iterator<char>(file)), {});
    int checks = 0;
    {
      Fixture f(xml);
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
      ++checks;
    }
    for (bool blue : {false, true}) {
      Fixture f(xml);
      f.ctx.game_progress = 4;
      f.tick();
      auto old = f.requests.back();
      f.ctx.blue = blue;
      f.ctx.hp = 62;
      f.tick();
      require(old->cancel, "health priority must halt patrol immediately");
      require(f.ctx.mission == "RECOVER_HOME", "low HP must retreat");
      auto home = f.requests.back();
      require(home->goal == (blue ? "home_blue" : "home_red"), "retreat must select referee team");
      home->progress = Progress::Succeeded;
      f.tick();
      const auto count = f.requests.size();
      f.tick();
      require(f.ctx.mode == "holding" && f.requests.size() == count, "home must hold without resending");
      f.ctx.hp = 63;
      f.tick();
      require(f.ctx.mission == "APPROACH_OBJECTIVE", "HP threshold boundary must resume patrol");
      ++checks;
    }
    {
      Fixture f(xml);
      f.ctx.game_progress = 4;
      f.ctx.heat = 350;
      f.tick();
      require(f.ctx.mission == "APPROACH_OBJECTIVE", "heat threshold boundary must be healthy");
      f.ctx.heat = 351;
      f.tick();
      require(f.ctx.mission == "RECOVER_HOME", "overheat must interrupt patrol");
      ++checks;
    }
    for (const auto fault : {"stale", "clock", "duplicate", "missing_source"}) {
      Fixture f(xml);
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
      Fixture f(xml);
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
      Fixture f(xml);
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
      auto changed = xml;
      const auto pos = changed.find("minimum_hp=\"63\"");
      require(pos != std::string::npos, "HP strategy threshold must be in XML");
      changed.replace(pos, std::string("minimum_hp=\"63\"").size(), "minimum_hp=\"101\"");
      Fixture f(changed);
      f.ctx.game_progress = 4;
      f.tick();
      require(f.ctx.mission == "RECOVER_HOME", "editing XML must change policy without recompilation");
      ++checks;
    }
    bool rejected = false;
    try { Fixture f("<root><BehaviorTree ID=\"Bad\"><UnknownAction/></BehaviorTree></root>"); }
    catch (const std::exception&) { rejected = true; }
    require(rejected, "unregistered XML node must fail startup");
    std::cout << "PASS " << checks + 1 << " XML strategy scenarios\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
