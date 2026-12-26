// Deterministic mission dispatcher: released jobs -> idle robots, greedy, Hungarian or fixed.
// Job rules (deadlines, cancellation, reassignment) live in fleet_core::JobBook.
#include <map>
#include <memory>

#include "fleet_core/assignment.hpp"
#include "fleet_core/job_book.hpp"
#include "rclcpp/rclcpp.hpp"
#include "warehouse_msgs/msg/fleet_event.hpp"
#include "warehouse_msgs/msg/heartbeat.hpp"
#include "warehouse_msgs/srv/assign_job.hpp"
#include "warehouse_msgs/srv/mission.hpp"

using warehouse_msgs::msg::FleetEvent;
using warehouse_msgs::msg::Heartbeat;
using warehouse_msgs::srv::AssignJob;
using warehouse_msgs::srv::Mission;

class Dispatcher : public rclcpp::Node {
 public:
  Dispatcher() : Node("dispatcher") {
    method_ = declare_parameter<std::string>("assignment", "fixed");
    if (method_ != "fixed" && method_ != "greedy" && method_ != "hungarian")
      throw std::runtime_error("assignment must be fixed, greedy or hungarian");
    const auto robots = declare_parameter<std::vector<std::string>>("robots");
    const auto ids = declare_parameter("job_ids", std::vector<std::string>{});
    const auto from = declare_parameter("job_pickups", std::vector<std::string>{});
    const auto to = declare_parameter("job_dropoffs", std::vector<std::string>{});
    const auto release = declare_parameter("job_releases", std::vector<double>{});
    const auto fixed = declare_parameter("job_robots", std::vector<std::string>{});
    const auto deadline = declare_parameter("job_deadlines", std::vector<double>{});
    const std::size_t n = ids.size();
    if (from.size() != n || to.size() != n || release.size() != n || fixed.size() != n ||
        deadline.size() != n)
      throw std::runtime_error("job parameter arrays differ in length");
    keep_open_ = declare_parameter("keep_open", false);  // stay available for submitted missions

    const auto names = declare_parameter<std::vector<std::string>>("pose_names");
    const auto values = declare_parameter<std::vector<double>>("pose_values");
    const bool has_zone = declare_parameter<std::vector<double>>("zone", std::vector<double>{}).size() == 4;
    for (std::size_t i = 0; i < names.size(); ++i)
      graph_.addVertex({names[i], values.at(3 * i), values.at(3 * i + 1), false, 1});
    for (int a = 0; a < graph_.size(); ++a)
      for (int b = a + 1; b < graph_.size(); ++b)
        if (!has_zone || (graph_.vertex(a).x < 0) == (graph_.vertex(b).x < 0)) graph_.addEdge(a, b);
    if (has_zone) graph_.addEdge("west_gate", "east_gate");

    for (std::size_t i = 0; i < n; ++i) {
      for (const auto& s : {from[i], to[i]})
        if (!graph_.contains(s)) throw std::runtime_error("job " + ids[i] + ": unknown station " + s);
      if (book_.add({ids[i], from[i], to[i], fixed[i], release[i], deadline[i]}) !=
          fleet_core::AddResult::kAdded)
        throw std::runtime_error("job id used twice: " + ids[i]);
    }

    events_ = create_publisher<FleetEvent>("/fleet/events",
                                           rclcpp::QoS(200).reliable().transient_local());
    event_sub_ = create_subscription<FleetEvent>(
        "/fleet/events", rclcpp::QoS(200).reliable().transient_local(), [this](const FleetEvent& m) {
          if (m.source != "agent" || start_ < 0) return;
          book_.agentEvent(m.type, m.robot, m.id, rclcpp::Time(m.stamp).seconds() - start_);
        });
    heartbeat_sub_ = create_subscription<Heartbeat>(
        "/fleet/heartbeats", rclcpp::QoS(20).reliable(), [this](const Heartbeat& m) { seen_[m.robot] = m; });
    for (const auto& r : robots) clients_[r] = create_client<AssignJob>("/" + r + "/assign_job");
    mission_ = create_service<Mission>(
        "/fleet/mission", [this](const std::shared_ptr<Mission::Request> in,
                                 std::shared_ptr<Mission::Response> out) { onMission(*in, *out); });
    timer_ = create_timer(std::chrono::milliseconds(200), [this, robots] { tick(robots); });
  }

 private:
  void event(const std::string& type, const std::string& robot, const std::string& id,
             const std::string& detail = {}) {
    FleetEvent m;
    m.stamp = now();
    m.source = "dispatcher";
    m.type = type;
    m.robot = robot;
    m.id = id;
    m.detail = detail;
    events_->publish(m);
  }

  void onMission(const Mission::Request& in, Mission::Response& out) {
    out.result = Mission::Response::REFUSED;
    if (start_ < 0) { out.reason = "fleet is not ready"; return; }
    if (in.command == Mission::Request::CANCEL) {
      if (book_.requestCancel(in.job_id)) out.result = Mission::Response::ACCEPTED;
      else out.reason = "unknown, already collected or already over";
      return;
    }
    if (in.command != Mission::Request::SUBMIT) { out.reason = "unknown command"; return; }
    if (!graph_.contains(in.pickup) || !graph_.contains(in.dropoff) || in.pickup == in.dropoff) {
      out.reason = "unknown or equal stations";
      return;
    }
    switch (book_.add({in.job_id, in.pickup, in.dropoff, "", 0.0, in.deadline_s})) {
      case fleet_core::AddResult::kAdded: out.result = Mission::Response::ACCEPTED; break;
      case fleet_core::AddResult::kDuplicate: out.result = Mission::Response::ALREADY_KNOWN; break;
      case fleet_core::AddResult::kConflict: out.reason = "id is empty or used by other work"; break;
    }
  }

  void offer(std::size_t job, const std::string& robot) {
    const auto spec = book_.jobs()[job].spec;
    auto request = std::make_shared<AssignJob::Request>();
    request->job_id = spec.id;
    request->pickup = spec.pickup;
    request->dropoff = spec.dropoff;
    offered_[robot] = now().seconds();
    book_.offer(job, robot, offered_[robot] - start_);
    clients_[robot]->async_send_request(
        request, [this, id = spec.id, robot](rclcpp::Client<AssignJob>::SharedFuture f) {
          book_.answer(id, robot, f.get()->accepted);
        });
  }

  void publishBookEvents() {
    for (const auto& e : book_.takeEvents())
      event(e.type, e.robot, e.id, e.type == "assigned" ? method_ : e.detail);
  }

  void tick(const std::vector<std::string>& robots) {
    if (now().nanoseconds() == 0) return;
    // The scenario clock starts once every robot is localized and ready for work.
    if (start_ < 0) {
      for (const auto& r : robots)
        if (!seen_.count(r) || !clients_[r]->service_is_ready()) {
          RCLCPP_WARN_THROTTLE(get_logger(), wall_clock_, 5000, "waiting for %s: heartbeat %s, service %s",
                               r.c_str(), seen_.count(r) ? "yes" : "no",
                               clients_[r]->service_is_ready() ? "yes" : "no");
          return;
        }
      start_ = now().seconds();
      event("scenario_started", "", "");
    }
    const double t = now().seconds() - start_;
    book_.tick(t, robots);
    for (std::size_t i : book_.unanswered(t, 2.0)) offer(i, book_.jobs()[i].owner);
    if (t >= next_recall_) {
      next_recall_ = t + 1.0;
      for (const auto& [robot, id] : book_.cancelsToSend()) {
        auto request = std::make_shared<AssignJob::Request>();
        request->cancel = true;
        request->job_id = id;
        clients_[robot]->async_send_request(request, [](rclcpp::Client<AssignJob>::SharedFuture) {});
      }
    }
    const std::vector<std::size_t> open = book_.open(t);
    publishBookEvents();
    if (!keep_open_ && book_.finished()) {
      if (!announced_) event("all_jobs_terminal", "", "");
      announced_ = true;
      return;
    }
    std::vector<fleet_core::Robot> idle;
    fleet_core::Graph graph = graph_;
    for (const auto& r : robots) {
      const auto it = seen_.find(r);
      // The heartbeat must be fresh and newer than the last offer, or `idle` may be out of date.
      if (it == seen_.end() || !it->second.idle || book_.down(r)) continue;
      const double stamp = rclcpp::Time(it->second.stamp).seconds();
      if (now().seconds() - stamp > 1.0 || stamp < offered_[r] + 0.5) continue;
      const int id = graph.addVertex({"robot:" + r, it->second.x, it->second.y, false, 1});
      for (int v = 0; v < graph_.size(); ++v)
        if ((graph.vertex(v).x < 0) == (it->second.x < 0)) graph.addEdge(id, v);
      idle.push_back({r, id});
    }
    if (idle.empty() || open.empty()) return;
    if (method_ == "fixed") {
      for (const auto& robot : idle)
        for (std::size_t i : open)
          if (book_.jobs()[i].spec.robot == robot.name) {
            offer(i, robot.name);
            break;
          }
      return;
    }
    std::vector<fleet_core::Job> jobs;
    for (std::size_t i : open)
      jobs.push_back({book_.jobs()[i].spec.id, graph.find(book_.jobs()[i].spec.pickup),
                      graph.find(book_.jobs()[i].spec.dropoff)});
    const auto cost =
        fleet_core::buildCostMatrix(graph, idle, jobs, fleet_core::CostUnit::kMillimetres);
    const auto plan = method_ == "greedy" ? fleet_core::assignGreedy(cost)
                                          : fleet_core::assignHungarian(cost);
    for (std::size_t r = 0; r < idle.size(); ++r)
      if (plan.job_of_robot[r] >= 0)
        offer(open[static_cast<std::size_t>(plan.job_of_robot[r])], idle[r].name);
  }

  std::string method_;
  fleet_core::JobBook book_;
  rclcpp::Service<Mission>::SharedPtr mission_;
  fleet_core::Graph graph_;
  double start_ = -1.0, next_recall_ = 0.0;
  bool announced_ = false, keep_open_ = false;
  rclcpp::Clock wall_clock_{RCL_STEADY_TIME};
  std::map<std::string, double> offered_;
  std::map<std::string, Heartbeat> seen_;
  std::map<std::string, rclcpp::Client<AssignJob>::SharedPtr> clients_;
  rclcpp::Publisher<FleetEvent>::SharedPtr events_;
  rclcpp::Subscription<FleetEvent>::SharedPtr event_sub_;
  rclcpp::Subscription<Heartbeat>::SharedPtr heartbeat_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Dispatcher>());
  rclcpp::shutdown();
}
