// ROS adapter for fleet_core::ScheduleExecutor: plans with CBS or prioritized search and drives the
// robot agents leg by leg. Unanswered commands are repeated; the core ignores late answers.
#include <fstream>
#include <map>
#include <memory>

#include "fleet_core/schedule.hpp"
#include "rclcpp/rclcpp.hpp"
#include "warehouse_msgs/msg/fleet_event.hpp"
#include "warehouse_msgs/msg/heartbeat.hpp"
#include "warehouse_msgs/msg/schedule.hpp"
#include "warehouse_msgs/srv/execute_leg.hpp"

using warehouse_msgs::msg::FleetEvent;
using warehouse_msgs::msg::Heartbeat;
using warehouse_msgs::msg::Schedule;
using warehouse_msgs::srv::ExecuteLeg;

class ScheduleNode : public rclcpp::Node {
 public:
  ScheduleNode() : Node("schedule") {
    mission_ = declare_parameter<std::string>("mission");
    planner_ = declare_parameter<std::string>("planner", "cbs");
    if (planner_ != "cbs" && planner_ != "prioritized") throw std::runtime_error("unknown planner");
    std::ifstream file(declare_parameter<std::string>("graph"));
    if (!file) throw std::runtime_error("cannot open the graph file");
    auto graph = fleet_core::parseGraph(file);
    const auto robots = declare_parameter<std::vector<std::string>>("robots");
    const auto starts = declare_parameter<std::vector<std::string>>("starts");
    const auto goals = declare_parameter<std::vector<std::string>>("goals");
    if (starts.size() != robots.size() || goals.size() != robots.size())
      throw std::runtime_error("robots, starts and goals differ in length");
    std::vector<fleet_core::Agent> agents;
    for (std::size_t i = 0; i < robots.size(); ++i) {
      agents.push_back({robots[i], graph.find(starts[i]), graph.find(goals[i])});
      clients_.push_back(create_client<ExecuteLeg>("/" + robots[i] + "/execute_leg"));
    }
    fleet_core::ScheduleConfig config;
    config.tick_seconds = declare_parameter("tick_seconds", 8.0);
    config.late_after = declare_parameter("late_after", 15.0);
    config.max_replans = static_cast<int>(declare_parameter("max_replans", 3));
    config.prioritized = planner_ == "prioritized";
    config.limits.wall = std::chrono::milliseconds(500);
    const auto zone = graph.contains("aisle") ? std::optional(graph.find("aisle")) : std::nullopt;
    core_ = std::make_unique<fleet_core::ScheduleExecutor>(graph, zone, agents, config);
    events_ = create_publisher<FleetEvent>("/fleet/events",
                                           rclcpp::QoS(200).reliable().transient_local());
    schedule_ = create_publisher<Schedule>("/fleet/schedule",
                                           rclcpp::QoS(10).reliable().transient_local());
    heartbeat_ = create_subscription<Heartbeat>(
        "/fleet/heartbeats", rclcpp::QoS(20).reliable(), [this](const Heartbeat& m) { seen_[m.robot] = true; });
    timer_ = create_timer(std::chrono::milliseconds(200), [this] { tick(); });
  }

 private:
  using Phase = fleet_core::ScheduleExecutor::Phase;

  void emit(const std::string& type, const std::string& robot, const std::string& detail, double t) {
    FleetEvent m;
    m.stamp = rclcpp::Time(static_cast<std::int64_t>(t * 1e9));
    m.source = "schedule";
    m.type = type;
    m.robot = robot;
    m.id = mission_;
    m.generation = core_->version();
    m.detail = detail;
    events_->publish(m);
    RCLCPP_INFO(get_logger(), "%s %s %s", type.c_str(), robot.c_str(), detail.c_str());
  }

  void tick() {
    const double t = now().seconds();
    if (t == 0) return;
    if (core_->version() == 0) {
      for (std::size_t i = 0; i < clients_.size(); ++i) {
        const auto& name = core_->agents()[i].name;
        if (seen_[name] && clients_[i]->service_is_ready()) continue;
        RCLCPP_WARN_THROTTLE(get_logger(), wall_, 5000, "waiting for %s", name.c_str());
        return;
      }
      emit("scenario_started", "", planner_, t);
      core_->begin(t);
    }
    for (const auto& c : core_->poll(t)) send(c, t);
    publish(t);
  }

  void send(const fleet_core::LegCommand& c, double t) {
    // New commands go out at once, repeats twice per second.
    const auto key = std::make_pair(c.seq, c.hold);
    auto& last = sent_[c.robot];
    if (last.first == key && t - last.second < 0.5) return;
    last = {key, t};
    auto request = std::make_shared<ExecuteLeg::Request>();
    request->version = c.version;
    request->seq = c.seq;
    request->hold = c.hold;
    request->cross = c.cross;
    request->origin = core_->graph().vertex(c.from).name;
    request->target = core_->graph().vertex(c.to).name;
    auto& client = clients_[static_cast<std::size_t>(c.robot)];
    client->async_send_request(request, [this, c](rclcpp::Client<ExecuteLeg>::SharedFuture f) {
      const auto reply = f.get();
      core_->onReply(c.robot, c.seq, static_cast<fleet_core::LegState>(reply->state),
                     reply->gate_version, now().seconds());
      publish(now().seconds());
    });
  }

  void publish(double t) {
    const auto& log = core_->events();
    if (published_ == log.size()) return;
    for (; published_ < log.size(); ++published_)
      emit(log[published_].type, log[published_].robot, log[published_].detail, log[published_].time);
    static const std::map<Phase, std::string> names{{Phase::kStaging, "staging"},
        {Phase::kRunning, "running"}, {Phase::kSettling, "settling"},
        {Phase::kFinished, "finished"}, {Phase::kFailed, "failed"}};
    Schedule m;
    m.stamp = now();
    m.mission = mission_;
    m.version = core_->version();
    m.planner = planner_;
    m.phase = names.at(core_->phase());
    for (std::size_t i = 0; i < core_->agents().size(); ++i) {
      m.robots.push_back(core_->agents()[i].name);
      m.progress.push_back(core_->graph().vertex(core_->confirmed(static_cast<int>(i))).name);
    }
    for (const auto& w : core_->windows()) {
      m.window_robots.push_back(core_->agents()[static_cast<std::size_t>(w.robot)].name);
      m.window_vertices.push_back(core_->graph().vertex(w.vertex).name);
      m.window_begins.push_back(w.begin);
      m.window_ends.push_back(w.end);
    }
    schedule_->publish(m);
    if (!announced_ && (core_->phase() == Phase::kFinished || core_->phase() == Phase::kFailed)) {
      announced_ = true;
      emit("all_jobs_terminal", "", m.phase, t);
    }
  }

  std::string mission_, planner_;
  std::unique_ptr<fleet_core::ScheduleExecutor> core_;
  std::size_t published_ = 0;
  bool announced_ = false;
  std::map<std::string, bool> seen_;
  std::map<int, std::pair<std::pair<std::uint64_t, bool>, double>> sent_;
  std::vector<rclcpp::Client<ExecuteLeg>::SharedPtr> clients_;
  rclcpp::Clock wall_{RCL_STEADY_TIME};
  rclcpp::Publisher<FleetEvent>::SharedPtr events_;
  rclcpp::Publisher<Schedule>::SharedPtr schedule_;
  rclcpp::Subscription<Heartbeat>::SharedPtr heartbeat_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScheduleNode>());
  rclcpp::shutdown();
}
